/*
 * ESP32-S3 (N16R8) OOK / FSK receiver for the STM32G431 power transmitter
 * ---------------------------------------------------------------------------
 * Needs : Arduino-ESP32 core 3.x (ESP-IDF 5.x)  -- IDF adc_continuous driver,
 *         no extra libraries.
 *
 * Wiring: identical to the CSS receiver
 *         STM32 PA4 (DAC) -> AC coupling / band filter (10..~30 kHz)
 *         -> re-bias to ~1.65 V -> ESP32-S3 GPIO1 (ADC1_CH0)
 *         STM32 GND ---------------- ESP32 GND   (common ground is a MUST)
 *         All tones (12, 15, 18 kHz) lie inside the 10..30 kHz filter.
 *
 * MODULATION must be the same as in the transmitter:
 *   MOD_OOK : 15 kHz carrier on/off
 *   MOD_FSK : bit 0 = 12 kHz, bit 1 = 18 kHz
 *   500 bit/s -> 160 ADC samples per bit at 80 kHz.
 *
 * Receiver (non-coherent, so no carrier phase / small clock error problems):
 *   1. every sample: subtract DC, mix with the tone(s) (I/Q)
 *   2. integrate-and-dump in HOP = 20 sample blocks (8 hops per bit)
 *   3. every hop: sum the last 8 blocks = exactly one bit window,
 *        OOK metric  m = |A|                (envelope)
 *        FSK metric  m = (A1-A0)/(A1+A0)    (tone contrast, -1..+1)
 *   4. SEARCH : normalised correlation of the last 32 bit-windows with the
 *               known preamble+sync pattern 0xAAAA 0xD391 (scale invariant,
 *               also finds the bit timing to 1/8 bit)
 *   5. PEAK   : keep the best correlation over the next bit (timing fine tune)
 *               and derive the OOK threshold (mid-point of the sync 1s / 0s)
 *   6. PAYLOAD: 48 bits, one decision per bit, early/late tracking (+-1 hop)
 *               follows the STM32 HSI16 clock drift
 *   7. CRC16-CCITT (0xFFFF, 0x1021) is checked, power_mW is printed.
 *
 * Serial (115200):
 *   FRAME,<ms>,<crc_ok>,<type>,<seq>,<power_mW>,<crc_rx>,<crc_calc>,<snr_dB>,
 *         <b0>,<b1>,<b2>,<b3>,<b4>,<b5>          (the 6 payload bytes)
 *   # ok=..  crc_bad=..  lost=..  adc_ovf=..     (statistics every 10 s)
 *   snr_dB = per-frame SNR in the 500 Hz bit-matched bandwidth, measured on the
 *            32 sync bits: (P_on - P_off) / P_off, P = amplitude^2 after
 *            integration (FSK: sent tone vs. the orthogonal tone;
 *            OOK: carrier-on bits vs. carrier-off bits).
 *            FSK: Eb/N0 = SNR.   OOK: Eb/N0 (average) = SNR - 3 dB.
 *
 * Use with the Python script ook_fsk_figures.py (COM14, 115200).
 */

#include <Arduino.h>
#include <math.h>
#include "esp_adc/adc_continuous.h"

/* ============================ CONFIG ============================ */
#define MOD_OOK           0
#define MOD_FSK           1
#define MODULATION        MOD_OOK          /* same as the transmitter        */

#define ADC_CH_NUM        ADC_CHANNEL_0      /* GPIO1 on S3, GPIO36 on ESP32 */
#define ADC_FS_HZ         80000U

#define BIT_RATE_HZ       500U
#define OOK_F_HZ          15000U
#define FSK_F0_HZ         12000U
#define FSK_F1_HZ         18000U

#define PATTERN           0xAAAAD391UL       /* preamble 0xAAAA + sync 0xD391  */
#define PATTERN_BITS      32U
#define PAYLOAD_BITS      48U
#define FRAME_TYPE        0x01

/* Derived */
#define SPB               (ADC_FS_HZ / BIT_RATE_HZ)    /* 160 samples / bit   */
#define HOPS_PER_BIT      8U
#define HOP               (SPB / HOPS_PER_BIT)         /* 20 samples          */
#define LO_N              80U      /* LO table length: all tones periodic in 80 */
#if (MODULATION == MOD_FSK)
  #define NTONES          2U
#else
  #define NTONES          1U
#endif

/* Detection thresholds */
#define DET_SCORE         0.80f    /* normalised correlation, 1.0 = perfect    */
#define MIN_LEVEL         800.0f   /* mean window amplitude (~10 ADC counts)   */
#define TRACK_GAIN        1.10f    /* neighbour hop must be 10 % better to move */
#define LOCKOUT_HOPS      (HOPS_PER_BIT * PATTERN_BITS)

#define HRING             1024U    /* hop history, power of two                */
#define HMASK             (HRING - 1U)

#define RING_DC_ALPHA     (1.0f / 1024.0f)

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
static float lo_c[NTONES][LO_N], lo_s[NTONES][LO_N];
static float accI[NTONES], accQ[NTONES];
static float blkI[NTONES][HOPS_PER_BIT], blkQ[NTONES][HOPS_PER_BIT];

static float hm[HRING];      /* metric per hop                      */
static float hl[HRING];      /* level per hop (gate)                */
static float ha0[HRING];     /* amplitude tone 0 (FSK)              */
static float ha1[HRING];     /* amplitude tone 1 (FSK) / carrier (OOK) */

static float    dc_est = 0.0f;
static bool     dc_init = false;
static uint32_t wr = 0;                      /* absolute sample count          */
static uint32_t hop_n = 0;                   /* absolute hop count             */

enum { S_SEARCH, S_PEAK, S_PAYLOAD };
static uint8_t  state = S_SEARCH;

static uint32_t lockout_until = 0;
static float    best_score = 0.0f;
static uint32_t best_hop = 0, peak_end = 0;

static float    thr = 0.0f;
static float    last_snr_db = 0.0f;
static uint32_t tc = 0;                      /* centre hop of the next bit     */
static uint8_t  pn = 0;
static uint8_t  pay_bits[PAYLOAD_BITS];

/* statistics */
static uint32_t frames_ok = 0, frames_crc_bad = 0, frames_lost = 0, adc_overflows = 0;
static int      last_seq = -1;

/* ============================ helpers ============================ */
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

static inline uint8_t pat_bit(uint8_t k)     /* k = 0 oldest ... 31 newest */
{
    return (uint8_t)((PATTERN >> (PATTERN_BITS - 1U - k)) & 1U);
}

static void dsp_init(void)
{
#if (MODULATION == MOD_FSK)
    const double f[NTONES] = {(double)FSK_F0_HZ, (double)FSK_F1_HZ};
#else
    const double f[NTONES] = {(double)OOK_F_HZ};
#endif
    for (uint32_t t = 0; t < NTONES; t++) {
        for (uint32_t n = 0; n < LO_N; n++) {
            double ph = 2.0 * M_PI * f[t] * (double)n / (double)ADC_FS_HZ;
            lo_c[t][n] = (float)cos(ph);
            lo_s[t][n] = (float)sin(ph);
        }
    }
}

/* normalised correlation of the last 32 bit windows (newest ends at hop h)
 * with the known pattern: 1.0 = perfect match, ~0 = noise */
static float sync_score(uint32_t h, float *mean_level)
{
    float v[PATTERN_BITS];
    float mu = 0.0f, lv = 0.0f;

    for (uint8_t k = 0; k < PATTERN_BITS; k++) {
        uint32_t idx = (h - HOPS_PER_BIT * (PATTERN_BITS - 1U - k)) & HMASK;
        v[k] = hm[idx];
        mu += v[k];
        lv += hl[idx];
    }
    mu /= (float)PATTERN_BITS;
    *mean_level = lv / (float)PATTERN_BITS;

    float num = 0.0f, den = 1e-9f;
    for (uint8_t k = 0; k < PATTERN_BITS; k++) {
        float d = v[k] - mu;
        num += pat_bit(k) ? d : -d;
        den += fabsf(d);
    }
    return num / den;
}

/* sync found at hop hb: set decision threshold, measure SNR */
static void lock_sync(uint32_t hb)
{
    float mh = 0.0f, ml = 0.0f, num = 0.0f, den = 1e-9f;
    uint8_t n1 = 0, n0 = 0;

    for (uint8_t k = 0; k < PATTERN_BITS; k++) {
        uint32_t idx = (hb - HOPS_PER_BIT * (PATTERN_BITS - 1U - k)) & HMASK;
        if (pat_bit(k)) { mh += hm[idx]; n1++; } else { ml += hm[idx]; n0++; }
        /* powers (amplitude^2): num = signal+noise, den = noise only */
#if (MODULATION == MOD_FSK)
        {
            float on  = pat_bit(k) ? ha1[idx] : ha0[idx];   /* tone that was sent  */
            float off = pat_bit(k) ? ha0[idx] : ha1[idx];   /* orthogonal tone     */
            num += on * on;
            den += off * off;
        }
#else
        if (pat_bit(k)) num += ha1[idx] * ha1[idx];         /* carrier on  = S+N   */
        else            den += ha1[idx] * ha1[idx];         /* carrier off = N     */
#endif
    }
#if (MODULATION == MOD_FSK)
    thr = 0.0f;
#else
    thr = 0.5f * (mh / (float)n1 + ml / (float)n0);
#endif
#if (MODULATION == MOD_FSK)
    float p_on  = num / (float)PATTERN_BITS;
    float p_off = den / (float)PATTERN_BITS;
#else
    float p_on  = num / (float)n1;
    float p_off = den / (float)n0;
#endif
    /* SNR in the matched-filter (1/T_bit = 500 Hz) bandwidth:
     * E[P_on] = S + N, E[P_off] = N  ->  SNR = (P_on - P_off) / P_off */
    float sig = p_on - p_off;
    if (sig < 1e-3f * p_off) sig = 1e-3f * p_off;           /* floor at -30 dB */
    last_snr_db = 10.0f * log10f(sig / (p_off + 1e-9f));

    tc = hb + HOPS_PER_BIT;      /* centre of the first payload bit */
    pn = 0;
}

/* ============================ frame decode ============================ */
static void decode_frame(void)
{
    uint8_t by[6];
    for (uint8_t i = 0; i < 6; i++) {
        uint8_t v = 0;
        for (uint8_t q = 0; q < 8; q++) v = (uint8_t)((v << 1) | pay_bits[i * 8 + q]);
        by[i] = v;
    }

    uint16_t crc_rx   = ((uint16_t)by[4] << 8) | by[5];
    uint16_t crc_calc = crc16_ccitt(by, 4);
    uint16_t power    = ((uint16_t)by[2] << 8) | by[3];
    bool ok = (by[0] == FRAME_TYPE) && (crc_calc == crc_rx);

    if (ok) {
        frames_ok++;
        if (last_seq >= 0) frames_lost += (uint8_t)(by[1] - (uint8_t)last_seq - 1U);
        last_seq = by[1];
    } else {
        frames_crc_bad++;
    }

    /* FRAME,ms,crc_ok,type,seq,power_mW,crc_rx,crc_calc,snr_dB,b0..b5 */
    Serial.printf("FRAME,%lu,%d,%u,%u,%u,%u,%u,%.1f", (unsigned long)millis(), ok ? 1 : 0,
                  by[0], by[1], power, crc_rx, crc_calc, last_snr_db);
    for (uint8_t j = 0; j < 6; j++) Serial.printf(",%u", by[j]);
    Serial.println();
}

/* ============================ per-hop processing ============================ */
static void on_hop(void)
{
    uint32_t h  = hop_n++;
    uint32_t bi = h % HOPS_PER_BIT;

    for (uint32_t t = 0; t < NTONES; t++) {
        blkI[t][bi] = accI[t];
        blkQ[t][bi] = accQ[t];
        accI[t] = 0.0f;
        accQ[t] = 0.0f;
    }
    if (h < HOPS_PER_BIT) return;               /* window not full yet */

    float A[NTONES];
    for (uint32_t t = 0; t < NTONES; t++) {
        float sI = 0.0f, sQ = 0.0f;
        for (uint32_t b = 0; b < HOPS_PER_BIT; b++) { sI += blkI[t][b]; sQ += blkQ[t][b]; }
        A[t] = sqrtf(sI * sI + sQ * sQ);
    }

    uint32_t r = h & HMASK;
#if (MODULATION == MOD_FSK)
    ha0[r] = A[0];
    ha1[r] = A[1];
    hm[r]  = (A[1] - A[0]) / (A[1] + A[0] + 1e-6f);
    hl[r]  = (A[0] > A[1]) ? A[0] : A[1];
#else
    ha0[r] = 0.0f;
    ha1[r] = A[0];
    hm[r]  = A[0];
    hl[r]  = A[0];
#endif

    if (state == S_SEARCH) {
        if (h < lockout_until || h < (HOPS_PER_BIT * PATTERN_BITS + HOPS_PER_BIT)) return;

        float lvl;
        float sc = sync_score(h, &lvl);
        if (sc > DET_SCORE && lvl > MIN_LEVEL) {
            best_score = sc;
            best_hop   = h;
            peak_end   = h + HOPS_PER_BIT;
            state = S_PEAK;
        }
    }
    else if (state == S_PEAK) {
        float lvl;
        float sc = sync_score(h, &lvl);
        if (sc > best_score) { best_score = sc; best_hop = h; }

        if (h >= peak_end) {
            lock_sync(best_hop);
            state = S_PAYLOAD;
        }
    }
    else { /* S_PAYLOAD */
        if (h < tc + 1U) return;                 /* need the late neighbour too */

        /* early / late tracking: choose the hop with the largest eye opening */
        uint32_t cand[3] = { tc - 1U, tc, tc + 1U };
        float    conf[3];
        for (uint8_t i = 0; i < 3; i++) conf[i] = fabsf(hm[cand[i] & HMASK] - thr);

        uint32_t pick = tc;
        float    cbest = conf[1] * TRACK_GAIN;
        if (conf[0] > cbest) { pick = cand[0]; cbest = conf[0]; }
        if (conf[2] > cbest) { pick = cand[2]; }

        pay_bits[pn++] = (hm[pick & HMASK] > thr) ? 1U : 0U;
        tc = pick + HOPS_PER_BIT;

        if (pn >= PAYLOAD_BITS) {
            decode_frame();
            lockout_until = h + LOCKOUT_HOPS;
            state = S_SEARCH;
        }
    }
}

static inline void on_sample(int16_t raw)
{
    if (!dc_init) { dc_est = (float)raw; dc_init = true; }
    dc_est += ((float)raw - dc_est) * RING_DC_ALPHA;
    float x = (float)raw - dc_est;

    uint32_t li = wr % LO_N;
    for (uint32_t t = 0; t < NTONES; t++) {
        accI[t] += x * lo_c[t][li];
        accQ[t] += x * lo_s[t][li];
    }
    wr++;
    if ((wr % HOP) == 0U) on_hop();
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
                    on_sample((int16_t)ADC_DATA(p));
                }
            }
        } else if (err == ESP_ERR_INVALID_STATE) {
            adc_overflows++;               /* processing too slow, samples lost */
            state = S_SEARCH;
            lockout_until = hop_n + HOPS_PER_BIT * 8U;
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
#if (MODULATION == MOD_FSK)
    Serial.println("# FSK receiver (12/18 kHz, 500 bit/s): ESP32-S3, ADC1 continuous 80 kHz");
#else
    Serial.println("# OOK receiver (15 kHz, 500 bit/s): ESP32-S3, ADC1 continuous 80 kHz");
#endif
    Serial.println("# FRAME,ms,crc_ok,type,seq,power_mW,crc_rx,crc_calc,snr_dB,b0..b5");

    dsp_init();
    adc_init();
    xTaskCreatePinnedToCore(rx_task, "ookfsk_rx", 8192, NULL, 5, NULL, 1);
}

void loop()
{
    vTaskDelay(pdMS_TO_TICKS(1000));
}