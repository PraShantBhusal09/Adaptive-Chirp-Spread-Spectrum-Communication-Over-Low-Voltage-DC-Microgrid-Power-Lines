/*
 * ESP32-S3 (N16R8) CSS receiver for the STM32G431 power transmitter
 * ---------------------------------------------------------------------------
 * Needs : Arduino-ESP32 core 3.x (ESP-IDF 5.x)  -- uses the IDF adc_continuous
 *         driver directly, no extra libraries.
 *
 * Wiring: STM32 PA4 (DAC) -> your AC coupling / band filter (10..~30 kHz)
 *         -> re-bias to ~1.65 V (2 x 10k divider from 3.3 V, via a capacitor)
 *         -> ESP32-S3 GPIO1 (ADC1_CH0)
 *         STM32 GND ---------------- ESP32 GND   (common ground is a MUST)
 *         The chirp is 10..20 kHz. The DAC images sit at 80..90 kHz, so the
 *         filter's UPPER cutoff must be ~30 kHz, NOT 110 kHz.
 *         (original ESP32: use GPIO36 instead of GPIO1, still ADC1_CH0)
 *
 * What it does
 *   - samples the signal at 80 kHz (chirp band is 10..20 kHz)
 *   - 80 kHz / 10 kHz bandwidth = 8 samples per chip, 1024 samples per symbol,
 *     so a plain radix-2 1024-point FFT gives exactly one bin per symbol value
 *   - de-chirp (multiply by conjugate base up-chirp) + FFT, peak = symbol
 *   - search  : preamble detection (3 strong windows, bin advancing by +32)
 *   - track   : symbol-aligned demod, finds the 2 sync words (0x2D, 0x35)
 *   - the preamble + sync symbols are used for a linear fit (offset + drift),
 *     which removes timing/CFO error caused by the STM32 HSI16 clock
 *   - 7 payload symbols -> 6 bytes [type, seq, pwr_hi, pwr_lo, crc_hi, crc_lo]
 *     CRC16-CCITT (0xFFFF, 0x1021) is checked, then power_mW is printed.
 *
 * Serial (115200):
 *   FRAME,<ms>,<crc_ok>,<type>,<seq>,<power_mW>,<crc_rx>,<crc_calc>,<snr_dB>,
 *         <sym0>,<sym1>,<sym2>,<sym3>,<sym4>,<sym5>,<sym6>
 *   # ok=..  crc_bad=..  lost=..  adc_ovf=..     (statistics every 10 s)
 *
 * Use with the Python script frame_view.py (COM14, 115200).
 */

#include <Arduino.h>
#include <math.h>
#include "esp_adc/adc_continuous.h"

/* ============================ CONFIG ============================ */
#define ADC_CH_NUM        ADC_CHANNEL_0      /* GPIO1 on S3, GPIO36 on ESP32 */
#define ADC_FS_HZ         80000U

/* CSS parameters: MUST match the transmitter */
#define CSS_SF            7U
#define CSS_M             (1U << CSS_SF)               /* 128 symbols       */
#define CSS_BW_HZ         10000.0
#define CSS_F0_HZ         10000.0
#define CSS_PREAMBLE      8U
#define CSS_SYNC1         0x2D
#define CSS_SYNC2         0x35
#define CSS_PAYLOAD_SYMS  7U
#define CSS_FRAME_TYPE    0x01

/* Derived */
#define SPC               (ADC_FS_HZ / (uint32_t)CSS_BW_HZ)   /* 8 samples/chip */
#define NS                (CSS_M * SPC)                        /* 1024 / symbol */
#define NFFT_LOG2         10U
#define NFFT              NS
#define BIN_WRAP          (NFFT - CSS_M)                       /* 896           */

/* Detection thresholds */
#define SEARCH_HOP        (32U * SPC)   /* 32 chips between search windows    */
#define DET_RATIO         16.0f         /* peak / mean-of-others               */
#define MIN_RMS_COUNTS    20.0f         /* ignore windows with no signal       */
#define SYNC_TOL          5.0f          /* bins                                */
#define PRE_TOL           3.0f          /* bins                                */

#define RING_SIZE         8192U         /* samples, power of two               */
#define RING_MASK         (RING_SIZE - 1U)

/* ============================ ADC ============================ */
#if CONFIG_IDF_TARGET_ESP32
  #define ADC_FORMAT      ADC_DIGI_OUTPUT_FORMAT_TYPE1
  #define ADC_DATA(p)     ((p)->type1.data)
  #define ADC_CHAN(p)     ((p)->type1.channel)
#else
  #define ADC_FORMAT      ADC_DIGI_OUTPUT_FORMAT_TYPE2
  #define ADC_DATA(p)     ((p)->type2.data)
  #define ADC_CHAN(p)     ((p)->type2.channel)
#endif

static adc_continuous_handle_t adc_handle = NULL;

/* ============================ DSP state ============================ */
static float ref_c[NS], ref_s[NS];          /* base up-chirp cos / sin        */
static float tw_c[NFFT / 2], tw_s[NFFT / 2];
static uint16_t bitrev[NFFT];
static float fre[NFFT], fim[NFFT];
static float Ecomb[CSS_M];

static int16_t  ring[RING_SIZE];
static uint32_t wr = 0;                     /* absolute number of samples     */

typedef struct { float bin; float ratio; float rms; } Peak_t;

enum { S_SEARCH, S_TRACK, S_PAYLOAD };
static uint8_t  state = S_SEARCH;

static uint32_t s_win = 0;                  /* next search window start       */
static uint8_t  det_n = 0;
static uint32_t det_w[3];
static float    det_b[3];

static uint32_t sym_s = 0;                  /* next symbol-aligned window     */
static float    hist[16];
static uint8_t  hn = 0;

static float    fit_o = 0, fit_d = 0;
static uint8_t  fit_n = 0;
static float    pay_bin[CSS_PAYLOAD_SYMS];
static uint8_t  pn = 0;
static float    last_ratio = 0;

/* statistics */
static uint32_t frames_ok = 0, frames_crc_bad = 0, frames_lost = 0, adc_overflows = 0;
static int      last_seq = -1;

/* ============================ helpers ============================ */
static inline float wrap128(float d)
{
    d = fmodf(d + 64.0f, 128.0f);
    if (d < 0.0f) d += 128.0f;
    return d - 64.0f;
}

static uint16_t crc16_ccitt(const uint8_t *d, uint16_t n)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < n; i++) {
        crc ^= (uint16_t)d[i] << 8;
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static void dsp_init(void)
{
    const double fs = (double)ADC_FS_HZ;
    const double T  = (double)CSS_M / CSS_BW_HZ;       /* 12.8 ms */
    const double mu = CSS_BW_HZ / T;

    for (uint32_t n = 0; n < NS; n++) {
        double t = (double)n / fs;
        double ph = 2.0 * M_PI * (CSS_F0_HZ * t + 0.5 * mu * t * t);
        ref_c[n] = (float)cos(ph);
        ref_s[n] = (float)sin(ph);
    }
    for (uint32_t k = 0; k < NFFT / 2; k++) {
        double a = -2.0 * M_PI * (double)k / (double)NFFT;
        tw_c[k] = (float)cos(a);
        tw_s[k] = (float)sin(a);
    }
    for (uint32_t i = 0; i < NFFT; i++) {
        uint32_t r = 0, x = i;
        for (uint32_t b = 0; b < NFFT_LOG2; b++) { r = (r << 1) | (x & 1U); x >>= 1; }
        bitrev[i] = (uint16_t)r;
    }
}

/* in-place radix-2 DIT FFT on fre/fim (NFFT = 1024 points) */
static void fftN(void)
{
    for (uint32_t i = 0; i < NFFT; i++) {
        uint32_t j = bitrev[i];
        if (j > i) {
            float t = fre[i]; fre[i] = fre[j]; fre[j] = t;
            t = fim[i]; fim[i] = fim[j]; fim[j] = t;
        }
    }
    for (uint32_t len = 2; len <= NFFT; len <<= 1) {
        uint32_t half = len >> 1, step = NFFT / len;
        for (uint32_t i = 0; i < NFFT; i += len) {
            for (uint32_t k = 0; k < half; k++) {
                float wc = tw_c[k * step], ws = tw_s[k * step];
                uint32_t a = i + k, b = a + half;
                float tr = fre[b] * wc - fim[b] * ws;
                float ti = fre[b] * ws + fim[b] * wc;
                fre[b] = fre[a] - tr;  fim[b] = fim[a] - ti;
                fre[a] += tr;          fim[a] += ti;
            }
        }
    }
}

/* de-chirp one NS-sample window and find the symbol bin (fractional) */
static Peak_t demod_window(uint32_t start)
{
    float mean = 0.0f;
    for (uint32_t i = 0; i < NS; i++) mean += (float)ring[(start + i) & RING_MASK];
    mean /= (float)NS;

    float var = 0.0f;
    for (uint32_t i = 0; i < NS; i++) {
        float x = (float)ring[(start + i) & RING_MASK] - mean;
        var += x * x;
        fre[i] =  x * ref_c[i];          /* x * exp(-j*phi) */
        fim[i] = -x * ref_s[i];
    }
    fftN();

    float sum = 0.0f, best = -1.0f;
    uint32_t kb = 0;
    for (uint32_t k = 0; k < CSS_M; k++) {
        uint32_t k2 = (k + BIN_WRAP) & (NFFT - 1U);
        float e = fre[k] * fre[k] + fim[k] * fim[k] + fre[k2] * fre[k2] + fim[k2] * fim[k2];
        Ecomb[k] = e;
        sum += e;
        if (e > best) { best = e; kb = k; }
    }

    float a = sqrtf(Ecomb[(kb + CSS_M - 1U) % CSS_M]);
    float b = sqrtf(Ecomb[kb]);
    float c = sqrtf(Ecomb[(kb + 1U) % CSS_M]);
    float den = a - 2.0f * b + c;
    float f = (den != 0.0f) ? 0.5f * (a - c) / den : 0.0f;
    if (f > 0.5f) f = 0.5f;
    if (f < -0.5f) f = -0.5f;

    Peak_t p;
    p.bin   = (float)kb + f;
    p.ratio = best / (sum - best + 1e-9f) * (float)(CSS_M - 1U);
    p.rms   = sqrtf(var / (float)NS);
    return p;
}

static inline bool is_strong(const Peak_t &p)
{
    return (p.ratio > DET_RATIO) && (p.rms > MIN_RMS_COUNTS);
}

/* ============================ frame decode ============================ */
static void decode_frame(void)
{
    uint8_t bits[CSS_PAYLOAD_SYMS * CSS_SF];
    int sym[CSS_PAYLOAD_SYMS];
    uint8_t n = 0;

    for (uint8_t j = 0; j < CSS_PAYLOAD_SYMS; j++) {
        float x = wrap128(pay_bin[j] - (fit_o + fit_d * (float)(fit_n + j)));
        int v = (int)lroundf(x);
        v = ((v % 128) + 128) % 128;
        sym[j] = v;
        for (int8_t q = CSS_SF - 1; q >= 0; q--) bits[n++] = (uint8_t)((v >> q) & 1);
    }

    uint8_t by[6];
    for (uint8_t i = 0; i < 6; i++) {
        uint8_t v = 0;
        for (uint8_t q = 0; q < 8; q++) v = (uint8_t)((v << 1) | bits[i * 8 + q]);
        by[i] = v;
    }

    uint16_t crc_rx   = ((uint16_t)by[4] << 8) | by[5];
    uint16_t crc_calc = crc16_ccitt(by, 4);
    uint16_t power    = ((uint16_t)by[2] << 8) | by[3];
    bool ok = (by[0] == CSS_FRAME_TYPE) && (crc_calc == crc_rx);

    if (ok) {
        frames_ok++;
        if (last_seq >= 0) frames_lost += (uint8_t)(by[1] - (uint8_t)last_seq - 1U);
        last_seq = by[1];
    } else {
        frames_crc_bad++;
    }

    /* FRAME,ms,crc_ok,type,seq,power_mW,crc_rx,crc_calc,snr_dB,sym0..sym6 */
    Serial.printf("FRAME,%lu,%d,%u,%u,%u,%u,%u,%.1f", (unsigned long)millis(), ok ? 1 : 0,
                  by[0], by[1], power, crc_rx, crc_calc, 10.0f * log10f(last_ratio));
    for (uint8_t j = 0; j < CSS_PAYLOAD_SYMS; j++) Serial.printf(",%d", sym[j]);
    Serial.println();
}

/* ============================ state machine ============================ */
static void try_sync(void)
{
    if (hn < 5) return;

    /* H[0] = newest */
    #define H(j) (hist[hn - 1U - (j)])
    float ref = H(2);
    uint8_t nP = 0;
    while ((2U + nP) < hn && nP < CSS_PREAMBLE && fabsf(wrap128(H(2U + nP) - ref)) <= PRE_TOL) nP++;

    if (nP < 3) return;
    if (fabsf(wrap128(H(1) - H(2) - (float)CSS_SYNC1)) > SYNC_TOL) return;
    if (fabsf(wrap128(H(0) - H(2) - (float)CSS_SYNC2)) > SYNC_TOL) return;

    /* residual = observed - known, chronological: preamble..., sync1, sync2 */
    float r[CSS_PREAMBLE + 2];
    uint8_t n = 0;
    for (uint8_t j = 0; j < nP; j++) r[n++] = wrap128(H(2U + nP - 1U - j) - 0.0f);
    r[n++] = wrap128(H(1) - (float)CSS_SYNC1);
    r[n++] = wrap128(H(0) - (float)CSS_SYNC2);

    float r0 = r[0];
    for (uint8_t j = 0; j < n; j++) r[j] = r0 + wrap128(r[j] - r0);

    /* least squares line r = o + d*i */
    float sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (uint8_t j = 0; j < n; j++) {
        sx += j; sy += r[j]; sxx += (float)j * j; sxy += (float)j * r[j];
    }
    float den = (float)n * sxx - sx * sx;
    fit_d = ((float)n * sxy - sx * sy) / den;
    fit_o = (sy - fit_d * sx) / (float)n;
    fit_n = n;
    pn = 0;
    state = S_PAYLOAD;
    #undef H
}

static void process(void)
{
    for (;;) {
        if (state == S_SEARCH) {
            if ((int32_t)(wr - s_win) < (int32_t)NS) return;

            Peak_t p = demod_window(s_win);
            if (is_strong(p)) {
                if (det_n == 3) {                         /* shift */
                    det_w[0] = det_w[1]; det_b[0] = det_b[1];
                    det_w[1] = det_w[2]; det_b[1] = det_b[2];
                    det_n = 2;
                }
                det_w[det_n] = s_win; det_b[det_n] = p.bin; det_n++;
                last_ratio = p.ratio;
            } else {
                det_n = 0;
            }

            if (det_n == 3) {
                bool ok = (fabsf(wrap128(det_b[1] - det_b[0] - 32.0f)) <= 4.0f) &&
                          (fabsf(wrap128(det_b[2] - det_b[1] - 32.0f)) <= 4.0f);
                if (ok) {
                    uint32_t wl = det_w[2], wf = det_w[0];
                    uint32_t boundary = wl - (uint32_t)(int32_t)lroundf(det_b[2] * (float)SPC);
                    int32_t d = (int32_t)(wf - boundary);
                    uint32_t m = (d > 0) ? (uint32_t)((d + (int32_t)NS - 1) / (int32_t)NS) : 0U;
                    sym_s = boundary + NS * m;
                    hn = 0;
                    det_n = 0;
                    state = S_TRACK;
                    continue;
                }
            }
            s_win += SEARCH_HOP;
        }
        else if (state == S_TRACK) {
            if ((int32_t)(wr - sym_s) < (int32_t)NS) return;

            Peak_t p = demod_window(sym_s);
            sym_s += NS;
            hist[hn++] = p.bin;
            if (p.ratio > 1.0f && hn <= 10U) last_ratio = p.ratio;
            try_sync();
            if (state == S_TRACK && hn >= 14U) {          /* no sync found */
                s_win = sym_s;
                state = S_SEARCH;
            }
        }
        else { /* S_PAYLOAD */
            if ((int32_t)(wr - sym_s) < (int32_t)NS) return;

            Peak_t p = demod_window(sym_s);
            sym_s += NS;
            pay_bin[pn++] = p.bin;
            if (pn >= CSS_PAYLOAD_SYMS) {
                decode_frame();
                s_win = sym_s;
                state = S_SEARCH;
            }
        }
    }
}

/* ============================ ADC task ============================ */
static void adc_init(void)
{
    adc_continuous_handle_cfg_t hcfg = {};
    hcfg.max_store_buf_size = 8192;
    hcfg.conv_frame_size    = 1024;
    ESP_ERROR_CHECK(adc_continuous_new_handle(&hcfg, &adc_handle));

    adc_digi_pattern_config_t pat = {};
    pat.atten     = ADC_ATTEN_DB_12;
    pat.channel   = ADC_CH_NUM;
    pat.unit      = ADC_UNIT_1;
    pat.bit_width = ADC_BITWIDTH_12;

    adc_continuous_config_t cfg = {};
    cfg.pattern_num    = 1;
    cfg.adc_pattern    = &pat;
    cfg.sample_freq_hz = ADC_FS_HZ;
    cfg.conv_mode      = ADC_CONV_SINGLE_UNIT_1;
    cfg.format         = ADC_FORMAT;
    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &cfg));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
}

static void rx_task(void *arg)
{
    static uint8_t buf[1024];
    uint32_t last_print = millis();

    for (;;) {
        uint32_t len = 0;
        esp_err_t err = adc_continuous_read(adc_handle, buf, sizeof(buf), &len, 100);

        if (err == ESP_OK) {
            for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= len; i += SOC_ADC_DIGI_RESULT_BYTES) {
                adc_digi_output_data_t *p = (adc_digi_output_data_t *)&buf[i];
                if (ADC_CHAN(p) == (uint32_t)ADC_CH_NUM) {
                    ring[wr & RING_MASK] = (int16_t)ADC_DATA(p);
                    wr++;
                }
            }
            process();
        } else if (err == ESP_ERR_INVALID_STATE) {
            adc_overflows++;               /* processing too slow, samples lost */
            state = S_SEARCH;
            s_win = wr;
            det_n = 0;
        }

        if (millis() - last_print > 10000U) {
            last_print = millis();
            Serial.printf("# ok=%lu crc_bad=%lu lost=%lu adc_ovf=%lu\n",
                          (unsigned long)frames_ok, (unsigned long)frames_crc_bad,
                          (unsigned long)frames_lost, (unsigned long)adc_overflows);
        }
    }
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println("# CSS receiver: ESP32-S3, ADC1 continuous 80 kHz");
    Serial.println("# FRAME,ms,crc_ok,type,seq,power_mW,crc_rx,crc_calc,snr_dB,sym0..sym6");

    dsp_init();
    adc_init();
    s_win = 0;
    xTaskCreatePinnedToCore(rx_task, "css_rx", 8192, NULL, 5, NULL, 1);
}

void loop()
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}