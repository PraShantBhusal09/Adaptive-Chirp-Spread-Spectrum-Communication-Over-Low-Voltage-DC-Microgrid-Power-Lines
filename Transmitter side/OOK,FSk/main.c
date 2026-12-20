/* USER CODE BEGIN Header */
/*
 * STM32G431KB - INA219 battery power monitor + flash log + OOK/FSK transmitter
 * CONTINUOUS VERSION: nothing sleeps
 *
 *   MODULATION = MOD_OOK : 15 kHz carrier keyed on/off      (bit 1 = carrier, bit 0 = silence)
 *   MODULATION = MOD_FSK : continuous-phase 2-FSK           (bit 0 = 12 kHz, bit 1 = 18 kHz)
 *   Bit rate 500 bit/s (200 DAC samples / bit), every tone has an integer number
 *   of cycles per bit (30 / 24 / 36) -> FSK tones are orthogonal.
 *
 *   every SAMPLE_PERIOD_MS : read INA219 power, print power_mW on USART2
 *                            (PA2, 115200 8N1)
 *   every 1 s  : average the samples, append it to the flash log, send it
 *                as one frame on the DAC (PA4) while sampling continues
 *                and print the frame on USART2 as:
 *                    TX,<seq>,<power_mW>,<10 frame bytes>
 *                (preamble 2 bytes, sync 2 bytes, payload 6 bytes)
 *
 * FRAME (80 bits = 160 ms, MSB first):
 *      0xAA 0xAA | 0xD3 0x91 | type(0x01) seq pwr_hi pwr_lo crc_hi crc_lo
 *      CRC16-CCITT (0xFFFF, 0x1021) over the first 4 payload bytes.
 *
 * Timebase: SysTick (HSI16). The RTC wake-up timer and Stop mode are not used.
 *
 * FLASH LOG (last 32 KB of flash, 0x08018000..0x0801FFFF, pages 48..63)
 *   4096 records ~ 68 minutes (one 1 s average each). Ring buffer, oldest
 *   2 KB page erased on wrap. A page erase pauses sampling for ~20 ms.
 *   Record (8 bytes, little-endian):
 *       uint16 seq        0..0xFFFE (0xFFFF = unused slot)
 *       uint16 power_mW
 *       uint32 uptime_s   seconds since last reset (from SysTick)
 *   Linker script MUST reserve it: FLASH LENGTH = 96K.
 *
 * CSV: with CSV_DUMP_AT_BOOT = 1 the whole log is printed after every reset,
 *      oldest first, followed by the live samples.
 *      Build with -O2 (the 100 kHz DAC interrupt must be fast).
 *
 * NOTE: Remove duplicate TIM6_DAC_IRQHandler / RTC_WKUP_IRQHandler from
 *       stm32g4xx_it.c. Enable HAL RTC + UART modules in stm32g4xx_hal_conf.h.
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---------------- Modulation select ---------------- */
#define MOD_OOK                 0
#define MOD_FSK                 1
#define MODULATION              MOD_OOK   /* MOD_OOK or MOD_FSK (same in the receiver!) */

/* ---------------- Schedule / options ---------------- */
#define SAMPLE_PERIOD_MS        100U       /* sensor read period             */
#define AVERAGE_WINDOW_MS       1000U      /* log + transmit period          */
#define CSV_DUMP_AT_BOOT        1          /* 1 = print log as CSV on USART2 */
#define UART_PRINT_EACH_READING 1          /* 1 = print each new reading     */
#define TX_PRINT_FRAME          1          /* 1 = print "TX,..." per frame   */

/* ---------------- Flash log ---------------- */
#define LOG_BASE_ADDR           0x08018000UL
#define LOG_PAGE_SIZE           2048UL
#define LOG_NUM_PAGES           16UL
#define LOG_REC_SIZE            8UL
#define LOG_RECS_PER_PAGE       (LOG_PAGE_SIZE / LOG_REC_SIZE)        /* 256  */
#define LOG_TOTAL_RECS          (LOG_NUM_PAGES * LOG_RECS_PER_PAGE)   /* 4096 */
#define LOG_FIRST_PAGE          ((LOG_BASE_ADDR - FLASH_BASE) / LOG_PAGE_SIZE) /* 48 */
/* Set to 1 for one boot to wipe the whole log, then set back to 0. */
#define LOG_ERASE_ALL_AT_BOOT   0

/* ---------------- INA219 ---------------- */
#define INA219_REG_CONFIG       0x00U
#define INA219_REG_SHUNT_V      0x01U
#define INA219_REG_BUS_V        0x02U
#define INA219_REG_POWER        0x03U
#define INA219_REG_CURRENT      0x04U
#define INA219_REG_CALIB        0x05U

#define INA219_CAL_VAL          4096U
#define INA219_CURRENT_LSB_MA   0.1f
#define INA219_POWER_LSB_MW     2.0f
#define INA219_CONFIG_16V       0x1917U   /* 11-bit, continuous: ~0.55 ms */

/* ---------------- DAC ---------------- */
#define DAC_REFERENCE_V         3.3f
#define DAC_OFFSET_V            1.65f
#define DAC_AMPLITUDE_V         1.2f
#define DAC_MAX_CODE            4095U
#define DAC_MID_CODE            ((DAC_OFFSET_V / DAC_REFERENCE_V) * DAC_MAX_CODE)
#define DAC_AMP_CODE            ((DAC_AMPLITUDE_V / DAC_REFERENCE_V) * DAC_MAX_CODE)

/* ---------------- OOK / FSK PHY ---------------- */
#define DAC_SAMPLE_RATE_HZ      100000U
#define BIT_RATE_HZ             500U
#define SAMPLES_PER_BIT         (DAC_SAMPLE_RATE_HZ / BIT_RATE_HZ)     /* 200 */

#define OOK_CARRIER_HZ          15000U     /* 30 cycles / bit */
#define FSK_F0_HZ               12000U     /* 24 cycles / bit */
#define FSK_F1_HZ               18000U     /* 36 cycles / bit */

/* 32-bit NCO phase increment per DAC sample */
#define PHASE_INC(f)            ((uint32_t)((((uint64_t)(f)) << 32) / DAC_SAMPLE_RATE_HZ))
#define SINE_TABLE_SIZE         256U

#define TX_PREAMBLE_BYTES       2U
#define TX_SYNC_BYTES           2U
#define TX_PAYLOAD_BYTES        6U
#define TX_FRAME_BYTES          (TX_PREAMBLE_BYTES + TX_SYNC_BYTES + TX_PAYLOAD_BYTES)  /* 10 */
#define TX_FRAME_BITS           (TX_FRAME_BYTES * 8U)                                    /* 80 */

#define TX_PREAMBLE_BYTE        0xAAU
#define TX_SYNC_WORD_1          0xD3U
#define TX_SYNC_WORD_2          0x91U
#define TX_FRAME_TYPE_POWER     0x01U

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
DAC_HandleTypeDef hdac1;

I2C_HandleTypeDef hi2c2;

RTC_HandleTypeDef hrtc;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

typedef struct
{
    float bus_voltage_V;
    float shunt_voltage_mV;
    float battery_voltage_V;
    float current_mA;
    float power_mW;
    uint8_t overflow;
} INA219_Readings_t;

typedef struct
{
    uint8_t init_step;
    uint8_t read_step;
    uint16_t cfg_check;
    uint32_t init_err[5];
    uint32_t read_err;
    uint32_t isr_at_fail;
    uint32_t state_at_fail;
    uint32_t ok_reads;
} INA219_Debug_t;

typedef struct
{
    uint16_t seq;
    uint16_t power_mW;
    uint32_t uptime_s;
} Log_Record_t;

INA219_Readings_t lipo = {0};   /* watch this in Live Expressions */
volatile uint32_t samples_missed = 0U;
INA219_Debug_t dbg = {0};

HAL_StatusTypeDef ina219_status = HAL_ERROR;
uint32_t i2c2_err_code = 0U;
uint8_t found_i2c_addr = 0U;
uint8_t ina_ready = 0U;
uint32_t ina_fail_count = 0U;
static uint16_t ina_addr_hal = (0x40U << 1);

/* Flash log state */
static uint32_t log_next_idx = 0U;
static uint16_t log_next_seq = 0U;
volatile uint32_t log_records_written = 0U;
volatile uint32_t log_page_erases = 0U;
volatile uint32_t log_fail_count = 0U;
volatile uint32_t log_last_error = 0U;

/* Transmitter state */
static uint16_t tx_sine_table[SINE_TABLE_SIZE];

static volatile uint8_t  tx_frame[TX_FRAME_BYTES];
static volatile uint8_t  tx_pending = 0U;
static volatile uint8_t  tx_active = 0U;
static volatile uint8_t  tx_bit_index = 0U;
static volatile uint16_t tx_sample_index = 0U;
static volatile uint8_t  tx_current_bit = 0U;
static volatile uint32_t tx_phase = 0U;

volatile uint32_t tx_frames_queued = 0U;
volatile uint32_t tx_frames_sent = 0U;
volatile uint32_t tx_samples_sent = 0U;
volatile uint8_t  tx_last_sequence = 0U;
volatile uint16_t tx_last_power_mW = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DAC1_Init(void);
static void MX_TIM6_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_RTC_Init(void);
/* USER CODE BEGIN PFP */
static uint8_t INA219_FindStandardAddr(void);
static HAL_StatusTypeDef INA219_WriteReg(uint8_t reg, uint16_t value);
static HAL_StatusTypeDef INA219_ReadReg(uint8_t reg, uint16_t *value);
static HAL_StatusTypeDef INA219_Init(uint16_t config_val, uint16_t cal_val);
static void I2C2_Recover(void);
static void INA219_Connect(void);
static void Dbg_CaptureFail(void);

static void Tx_GenerateSineTable(void);
static uint16_t Tx_CRC16_CCITT(const uint8_t *data, uint16_t length);
static uint8_t Tx_QueuePowerFrame(float power_mW, uint8_t sequence);

static void Log_Init(void);
static HAL_StatusTypeDef Log_Append(uint16_t power_mW, uint32_t uptime_s);
#if LOG_ERASE_ALL_AT_BOOT
static void Log_EraseAll(void);
#endif
#if CSV_DUMP_AT_BOOT
static void Log_DumpCsv(void);
#endif

static uint8_t U32ToStr(uint32_t v, char *dst);
#if UART_PRINT_EACH_READING
static void Uart_PrintSample(uint16_t power_mW);
#endif
#if TX_PRINT_FRAME
static void Uart_PrintTxFrame(void);
#endif

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ========================== INA219 ========================== */

static void Dbg_CaptureFail(void)
{
    dbg.isr_at_fail = hi2c2.Instance->ISR;
    dbg.state_at_fail = (uint32_t)hi2c2.State;
}

static uint8_t INA219_FindStandardAddr(void)
{
    const uint8_t addrs[] = {0x40U, 0x41U, 0x44U, 0x45U};

    for (uint32_t i = 0U; i < (sizeof(addrs) / sizeof(addrs[0])); i++)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c2, (uint16_t)(addrs[i] << 1), 3U, 50U) == HAL_OK)
        {
            return addrs[i];
        }
    }
    return 0U;
}

static HAL_StatusTypeDef INA219_WriteReg(uint8_t reg, uint16_t value)
{
    uint8_t tx[2];
    tx[0] = (uint8_t)(value >> 8);
    tx[1] = (uint8_t)(value & 0xFFU);

    return HAL_I2C_Mem_Write(&hi2c2, ina_addr_hal, reg, I2C_MEMADD_SIZE_8BIT,
                             tx, 2U, 100U);
}

static HAL_StatusTypeDef INA219_ReadReg(uint8_t reg, uint16_t *value)
{
    uint8_t rx[2] = {0U, 0U};
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(&hi2c2, ina_addr_hal, reg,
                                            I2C_MEMADD_SIZE_8BIT, rx, 2U, 100U);
    if (st == HAL_OK)
    {
        *value = ((uint16_t)rx[0] << 8) | rx[1];
    }
    return st;
}

static HAL_StatusTypeDef INA219_Init(uint16_t config_val, uint16_t cal_val)
{
    dbg.init_step = 1U;

    if (HAL_I2C_IsDeviceReady(&hi2c2, ina_addr_hal, 3U, 100U) != HAL_OK)
    {
        dbg.init_err[0] = HAL_I2C_GetError(&hi2c2);
        Dbg_CaptureFail();
        return HAL_ERROR;
    }

    dbg.init_step = 2U;
    if (INA219_WriteReg(INA219_REG_CONFIG, 0x8000U) != HAL_OK)
    {
        dbg.init_err[1] = HAL_I2C_GetError(&hi2c2);
        Dbg_CaptureFail();
        return HAL_ERROR;
    }
    HAL_Delay(2U);

    dbg.init_step = 3U;
    if (INA219_WriteReg(INA219_REG_CALIB, cal_val) != HAL_OK)
    {
        dbg.init_err[2] = HAL_I2C_GetError(&hi2c2);
        Dbg_CaptureFail();
        return HAL_ERROR;
    }

    dbg.init_step = 4U;
    if (INA219_WriteReg(INA219_REG_CONFIG, config_val) != HAL_OK)
    {
        dbg.init_err[3] = HAL_I2C_GetError(&hi2c2);
        Dbg_CaptureFail();
        return HAL_ERROR;
    }

    dbg.init_step = 5U;
    if (INA219_ReadReg(INA219_REG_CONFIG, &dbg.cfg_check) != HAL_OK)
    {
        dbg.init_err[4] = HAL_I2C_GetError(&hi2c2);
        Dbg_CaptureFail();
        return HAL_ERROR;
    }

    dbg.init_step = 6U;
    return (dbg.cfg_check == config_val) ? HAL_OK : HAL_ERROR;
}

static void I2C2_Recover(void)
{
    (void)HAL_I2C_DeInit(&hi2c2);
    MX_I2C2_Init();
}

static void INA219_Connect(void)
{
    found_i2c_addr = INA219_FindStandardAddr();

    if (found_i2c_addr != 0U)
    {
        ina_addr_hal = (uint16_t)(found_i2c_addr << 1);
        ina219_status = INA219_Init(INA219_CONFIG_16V, INA219_CAL_VAL);  /* continuous */
        ina_ready = (ina219_status == HAL_OK) ? 1U : 0U;
        HAL_Delay(2U);              /* wait for the first conversion */
    }
    else
    {
        ina219_status = HAL_ERROR;
        ina_ready = 0U;
    }

    i2c2_err_code = HAL_I2C_GetError(&hi2c2);
}

/* ========================== FLASH LOG ========================== */

static inline const Log_Record_t *Log_Slot(uint32_t idx)
{
    return (const Log_Record_t *)(LOG_BASE_ADDR + (idx * LOG_REC_SIZE));
}

static uint8_t Log_SlotEmpty(uint32_t idx)
{
    const uint32_t *w = (const uint32_t *)Log_Slot(idx);
    return ((w[0] == 0xFFFFFFFFUL) && (w[1] == 0xFFFFFFFFUL)) ? 1U : 0U;
}

static uint8_t Log_PageBlank(uint32_t page_in_log)
{
    const uint32_t *w = (const uint32_t *)(LOG_BASE_ADDR + (page_in_log * LOG_PAGE_SIZE));

    for (uint32_t i = 0U; i < (LOG_PAGE_SIZE / 4U); i++)
    {
        if (w[i] != 0xFFFFFFFFUL)
        {
            return 0U;
        }
    }
    return 1U;
}

static uint16_t Log_NextSeq(uint16_t seq)
{
    seq++;
    if (seq == 0xFFFFU)
    {
        seq = 0U;
    }
    return seq;
}

static void Log_ClearFlashErrors(void)
{
    FLASH->SR = FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR |
                FLASH_SR_PGAERR | FLASH_SR_SIZERR | FLASH_SR_PGSERR |
                FLASH_SR_MISERR | FLASH_SR_FASTERR | FLASH_SR_RDERR |
                FLASH_SR_EOP;
}

static HAL_StatusTypeDef Log_ErasePage(uint32_t page_in_log)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0U;

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks     = FLASH_BANK_1;
    erase.Page      = LOG_FIRST_PAGE + page_in_log;
    erase.NbPages   = 1U;

    Log_ClearFlashErrors();
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &page_error);
    if (st == HAL_OK)
    {
        log_page_erases++;
    }
    return st;
}

/*
 * Find where to continue after a reset.
 *  - If there are empty slots: write position = first empty slot whose
 *    predecessor (circular) is used.
 *  - If the log is completely full (just after a wrap-around): the write
 *    position is the OLDEST record, found where seq stops counting up by 1.
 */
static void Log_Init(void)
{
    uint32_t empty_count = 0U;
    uint32_t boundary = 0U;
    uint8_t  found = 0U;

#if LOG_ERASE_ALL_AT_BOOT
    Log_EraseAll();
#endif

    for (uint32_t i = 0U; i < LOG_TOTAL_RECS; i++)
    {
        if (Log_SlotEmpty(i) != 0U)
        {
            empty_count++;

            uint32_t prev = (i == 0U) ? (LOG_TOTAL_RECS - 1U) : (i - 1U);
            if ((found == 0U) && (Log_SlotEmpty(prev) == 0U))
            {
                found = 1U;
                boundary = i;
            }
        }
    }

    if (empty_count == LOG_TOTAL_RECS)
    {
        log_next_idx = 0U;
        log_next_seq = 0U;
    }
    else if (found != 0U)
    {
        uint32_t prev = (boundary == 0U) ? (LOG_TOTAL_RECS - 1U) : (boundary - 1U);
        log_next_idx = boundary;
        log_next_seq = Log_NextSeq(Log_Slot(prev)->seq);
    }
    else
    {
        /* Full log: find the discontinuity in seq = oldest record. */
        log_next_idx = 0U;
        log_next_seq = Log_NextSeq(Log_Slot(LOG_TOTAL_RECS - 1U)->seq);

        for (uint32_t i = 0U; i < LOG_TOTAL_RECS; i++)
        {
            uint32_t prev = (i == 0U) ? (LOG_TOTAL_RECS - 1U) : (i - 1U);
            if (Log_Slot(i)->seq != Log_NextSeq(Log_Slot(prev)->seq))
            {
                log_next_idx = i;
                log_next_seq = Log_NextSeq(Log_Slot(prev)->seq);
                break;
            }
        }
    }
}

#if LOG_ERASE_ALL_AT_BOOT
static void Log_EraseAll(void)
{
    if (HAL_FLASH_Unlock() == HAL_OK)
    {
        for (uint32_t p = 0U; p < LOG_NUM_PAGES; p++)
        {
            (void)Log_ErasePage(p);
        }
        (void)HAL_FLASH_Lock();
    }
}
#endif

static HAL_StatusTypeDef Log_AppendUnlocked(uint16_t power_mW, uint32_t uptime_s)
{
    HAL_StatusTypeDef st;
    uint32_t tries;

    for (tries = 0U; tries < LOG_TOTAL_RECS; tries++)
    {
        if ((log_next_idx % LOG_RECS_PER_PAGE) == 0U)
        {
            uint32_t page = log_next_idx / LOG_RECS_PER_PAGE;
            if (Log_PageBlank(page) == 0U)
            {
                st = Log_ErasePage(page);
                if (st != HAL_OK)
                {
                    return st;
                }
            }
        }

        if (Log_SlotEmpty(log_next_idx) != 0U)
        {
            break;
        }
        log_next_idx = (log_next_idx + 1U) % LOG_TOTAL_RECS;
    }

    if (tries >= LOG_TOTAL_RECS)
    {
        return HAL_ERROR;
    }

    Log_Record_t rec;
    rec.seq      = log_next_seq;
    rec.power_mW = power_mW;
    rec.uptime_s = uptime_s;

    uint64_t data;
    memcpy(&data, &rec, sizeof(data));

    uint32_t addr = LOG_BASE_ADDR + (log_next_idx * LOG_REC_SIZE);

    Log_ClearFlashErrors();
    st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr, data);
    if (st != HAL_OK)
    {
        return st;
    }

    if (memcmp((const void *)addr, &rec, sizeof(rec)) != 0)
    {
        return HAL_ERROR;
    }

    log_next_idx = (log_next_idx + 1U) % LOG_TOTAL_RECS;
    log_next_seq = Log_NextSeq(log_next_seq);
    log_records_written++;
    return HAL_OK;
}

static HAL_StatusTypeDef Log_Append(uint16_t power_mW, uint32_t uptime_s)
{
    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        log_fail_count++;
        return HAL_ERROR;
    }

    HAL_StatusTypeDef st = Log_AppendUnlocked(power_mW, uptime_s);

    if (st != HAL_OK)
    {
        log_fail_count++;
        log_last_error = HAL_FLASH_GetError();
    }

    (void)HAL_FLASH_Lock();
    return st;
}

/* ========================== UART / CSV (USART2 TX, PA2) ========================== */

/* Always compiled: used by the boot dump and by the per-reading print. */
static uint8_t U32ToStr(uint32_t v, char *dst)
{
    char t[10];
    uint8_t n = 0U;

    do
    {
        t[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    } while (v != 0U);

    for (uint8_t i = 0U; i < n; i++)
    {
        dst[i] = t[n - 1U - i];
    }
    return n;
}

#if CSV_DUMP_AT_BOOT
/* Prints seq,uptime_s,power_mW for every used slot, oldest first. */
static void Log_DumpCsv(void)
{
    static const char header[] = "seq,uptime_s,power_mW\r\n";
    char line[40];

    (void)HAL_UART_Transmit(&huart2, (uint8_t *)header, (uint16_t)(sizeof(header) - 1U), 100U);

    /* log_next_idx is the write position = oldest record when the log is
     * full, or the first empty slot otherwise; walking from there in a
     * circle lists the records in time order (empty slots are skipped). */
    for (uint32_t k = 0U; k < LOG_TOTAL_RECS; k++)
    {
        uint32_t idx = (log_next_idx + k) % LOG_TOTAL_RECS;

        if (Log_SlotEmpty(idx) == 0U)
        {
            const Log_Record_t *r = Log_Slot(idx);
            uint8_t n = 0U;

            n += U32ToStr(r->seq, &line[n]);
            line[n++] = ',';
            n += U32ToStr(r->uptime_s, &line[n]);
            line[n++] = ',';
            n += U32ToStr(r->power_mW, &line[n]);
            line[n++] = '\r';
            line[n++] = '\n';

            (void)HAL_UART_Transmit(&huart2, (uint8_t *)line, n, 100U);
        }
    }

    (void)HAL_UART_DeInit(&huart2);   /* generated MspDeInit stops clock + pins */
}
#endif

#if UART_PRINT_EACH_READING
/* Prints one power value (mW) per line. Kept short so it fits in 1 ms
 * at 115200 baud (max 7 characters = 0.6 ms). */
static void Uart_PrintSample(uint16_t power_mW)
{
    char line[8];
    uint8_t n = U32ToStr(power_mW, line);

    line[n++] = '\r';
    line[n++] = '\n';

    (void)HAL_UART_Transmit(&huart2, (uint8_t *)line, n, 10U);
}
#endif

/* ========================== OOK / FSK PHY ========================== */

/* One sine period, 256 entries, already scaled to DAC codes. */
static void Tx_GenerateSineTable(void)
{
    for (uint32_t n = 0U; n < SINE_TABLE_SIZE; n++)
    {
        float s = (float)sin(2.0 * M_PI * (double)n / (double)SINE_TABLE_SIZE);
        float code = (float)DAC_MID_CODE + ((float)DAC_AMP_CODE * s);

        if (code < 0.0f) code = 0.0f;
        if (code > 4095.0f) code = 4095.0f;

        tx_sine_table[n] = (uint16_t)(code + 0.5f);
    }
}

static uint16_t Tx_CRC16_CCITT(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;

    for (uint16_t i = 0U; i < length; i++)
    {
        crc ^= (uint16_t)data[i] << 8;

        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/*
 * Frame bytes: [0..1] preamble 0xAA 0xAA, [2..3] sync 0xD3 0x91,
 *              [4] type 0x01, [5] sequence, [6..7] power_mW MSB first,
 *              [8..9] CRC16 (over bytes 4..7) MSB first
 */
static uint8_t Tx_QueuePowerFrame(float power_mW, uint8_t sequence)
{
    uint8_t frame[TX_FRAME_BYTES];
    uint16_t power_value;
    uint8_t queued = 0U;

    if (power_mW < 0.0f)
    {
        power_value = 0U;
    }
    else if (power_mW > 65535.0f)
    {
        power_value = 65535U;
    }
    else
    {
        power_value = (uint16_t)(power_mW + 0.5f);
    }

    frame[0] = TX_PREAMBLE_BYTE;
    frame[1] = TX_PREAMBLE_BYTE;
    frame[2] = TX_SYNC_WORD_1;
    frame[3] = TX_SYNC_WORD_2;
    frame[4] = TX_FRAME_TYPE_POWER;
    frame[5] = sequence;
    frame[6] = (uint8_t)(power_value >> 8);
    frame[7] = (uint8_t)(power_value & 0xFFU);

    uint16_t crc = Tx_CRC16_CCITT(&frame[4], 4U);
    frame[8] = (uint8_t)(crc >> 8);
    frame[9] = (uint8_t)(crc & 0xFFU);

    __disable_irq();

    if ((tx_active == 0U) && (tx_pending == 0U))
    {
        for (uint8_t i = 0U; i < TX_FRAME_BYTES; i++)
        {
            tx_frame[i] = frame[i];
        }

        tx_last_sequence = sequence;
        tx_last_power_mW = power_value;
        tx_pending = 1U;
        tx_frames_queued++;

        TIM6->CNT = 0U;
        TIM6->SR = 0U;
        TIM6->DIER |= TIM_DIER_UIE;
        TIM6->CR1 |= TIM_CR1_CEN;

        queued = 1U;
    }

    __enable_irq();
    return queued;
}

#if TX_PRINT_FRAME
/* Prints: TX,<seq>,<power_mW>,<10 frame bytes>   (~45 characters = ~4 ms)
 * Called from main loop only. */
static void Uart_PrintTxFrame(void)
{
    char line[80];
    uint8_t n = 0U;

    line[n++] = 'T';
    line[n++] = 'X';
    line[n++] = ',';
    n += U32ToStr(tx_last_sequence, &line[n]);
    line[n++] = ',';
    n += U32ToStr(tx_last_power_mW, &line[n]);

    for (uint8_t i = 0U; i < TX_FRAME_BYTES; i++)
    {
        line[n++] = ',';
        n += U32ToStr(tx_frame[i], &line[n]);
    }
    line[n++] = '\r';
    line[n++] = '\n';

    (void)HAL_UART_Transmit(&huart2, (uint8_t *)line, n, 20U);
}
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint8_t  sequence_number = 0U;
  uint32_t next_tick = 0U;
  uint32_t window_start = 0U;
  uint32_t sum_mW = 0U;
  uint32_t sum_count = 0U;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DAC1_Init();
  MX_TIM6_Init();
  MX_I2C2_Init();
  MX_USART2_UART_Init();
  MX_RTC_Init();
  /* USER CODE BEGIN 2 */
  __HAL_RCC_PWR_CLK_ENABLE();

  Tx_GenerateSineTable();

  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 0U, 0U);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

  Log_Init();

#if CSV_DUMP_AT_BOOT
  Log_DumpCsv();                /* prints the log, then switches USART2 off */
  MX_USART2_UART_Init();        /* back on for the live samples */
#endif

  if (HAL_DAC_Start(&hdac1, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, (uint32_t)DAC_MID_CODE);

  HAL_Delay(50U);               /* let the INA219 power up */
  INA219_Connect();

  next_tick = HAL_GetTick();
  window_start = next_tick;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    while ((int32_t)(HAL_GetTick() - next_tick) < 0)
    {
    }

    uint32_t now = HAL_GetTick();
    samples_missed += now - next_tick;          /* 0 when on time */
    next_tick = now + SAMPLE_PERIOD_MS;

    if (ina_ready == 0U)
    {
        I2C2_Recover();
        INA219_Connect();
    }

    if (ina_ready != 0U)
    {
        uint16_t raw = 0U;

        ina219_status = INA219_ReadReg(INA219_REG_POWER, &raw);
        if (ina219_status == HAL_OK)
        {
            uint32_t mw = (uint32_t)raw * (uint32_t)INA219_POWER_LSB_MW;
            if (mw > 65535U) mw = 65535U;

            lipo.power_mW = (float)mw;
            sum_mW += mw;
            sum_count++;
#if UART_PRINT_EACH_READING
            Uart_PrintSample((uint16_t)mw);
#endif
        }
        else
        {
            ina_fail_count++;
            ina_ready = 0U;
        }

        /* Other fields of lipo: one extra register at a time, each
         * refreshed every 100 ms, to keep the loop short. */
        uint32_t slot = now % 100U;
        uint16_t v = 0U;

        if ((slot == 10U) && (INA219_ReadReg(INA219_REG_BUS_V, &v) == HAL_OK))
        {
            lipo.overflow = (uint8_t)(v & 0x01U);
            lipo.bus_voltage_V = (float)(v >> 3) * 0.004f;
        }
        else if ((slot == 40U) && (INA219_ReadReg(INA219_REG_SHUNT_V, &v) == HAL_OK))
        {
            lipo.shunt_voltage_mV = (float)((int16_t)v) * 0.01f;
            lipo.battery_voltage_V = lipo.bus_voltage_V + (lipo.shunt_voltage_mV / 1000.0f);
        }
        else if ((slot == 70U) && (INA219_ReadReg(INA219_REG_CURRENT, &v) == HAL_OK))
        {
            lipo.current_mA = (float)((int16_t)v) * INA219_CURRENT_LSB_MA;
        }
    }

    if ((now - window_start) >= AVERAGE_WINDOW_MS)
    {
        window_start = now;

        uint16_t bus = 0U;
        uint8_t valid = 0U;
        if ((ina_ready != 0U) && (INA219_ReadReg(INA219_REG_BUS_V, &bus) == HAL_OK))
        {
            valid = ((bus & 0x0001U) == 0U) ? 1U : 0U;   /* overflow flag */
            /* restore calibration in case the sensor was reset */
            (void)INA219_WriteReg(INA219_REG_CALIB, INA219_CAL_VAL);
        }

        if ((valid != 0U) && (sum_count != 0U))
        {
            uint16_t avg = (uint16_t)(sum_mW / sum_count);

            /* Flash first, DAC second: a page erase stalls the CPU. */
            (void)Log_Append(avg, now / 1000U);

            if (Tx_QueuePowerFrame((float)avg, sequence_number) != 0U)
            {
#if TX_PRINT_FRAME
                Uart_PrintTxFrame();     /* tell the PC which frame is on the air */
#endif
                sequence_number++;       /* the TIM6 interrupt sends it */
            }
        }
        sum_mW = 0U;
        sum_count = 0U;
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief DAC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC1_Init(void)
{

  /* USER CODE BEGIN DAC1_Init 0 */

  /* USER CODE END DAC1_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC1_Init 1 */

  /* USER CODE END DAC1_Init 1 */

  /** DAC Initialization
  */
  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_Trigger2 = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC1_Init 2 */

  /* USER CODE END DAC1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x10320309;   /* 400 kHz at 16 MHz; set the same in CubeMX */
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 127;
  hrtc.Init.SynchPrediv = 255;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  hrtc.Init.OutPutPullUp = RTC_OUTPUT_PULLUP_NONE;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 0;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 159;                       /* 16 MHz / 160 = 100 kHz */
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ============================ TIM6 ISR (100 kHz) ============================ */

static inline uint8_t Tx_FrameBit(uint8_t index)
{
    return (uint8_t)((tx_frame[index >> 3] >> (7U - (index & 7U))) & 0x01U);
}

void TIM6_DAC_IRQHandler(void)
{
    if ((TIM6->SR & TIM_SR_UIF) != 0U)
    {
        TIM6->SR = (uint32_t)~TIM_SR_UIF;

        if ((tx_active == 0U) && (tx_pending != 0U))
        {
            tx_pending = 0U;
            tx_active = 1U;
            tx_bit_index = 0U;
            tx_sample_index = 0U;
            tx_phase = 0U;
            tx_current_bit = Tx_FrameBit(0U);
        }

        if (tx_active != 0U)
        {
            uint16_t out;

#if (MODULATION == MOD_FSK)
            /* continuous-phase 2-FSK: only the phase step changes per bit */
            tx_phase += (tx_current_bit != 0U) ? PHASE_INC(FSK_F1_HZ) : PHASE_INC(FSK_F0_HZ);
            out = tx_sine_table[tx_phase >> 24];
#else
            /* OOK: carrier for 1, mid-level (silence) for 0 */
            tx_phase += PHASE_INC(OOK_CARRIER_HZ);
            out = (tx_current_bit != 0U) ? tx_sine_table[tx_phase >> 24]
                                         : (uint16_t)DAC_MID_CODE;
#endif
            DAC1->DHR12R1 = out;
            tx_samples_sent++;

            tx_sample_index++;
            if (tx_sample_index >= SAMPLES_PER_BIT)
            {
                tx_sample_index = 0U;
                tx_bit_index++;

                if (tx_bit_index >= TX_FRAME_BITS)
                {
                    tx_active = 0U;
                    tx_frames_sent++;
                    DAC1->DHR12R1 = (uint16_t)DAC_MID_CODE;
                    TIM6->CR1  &= ~TIM_CR1_CEN;
                    TIM6->DIER &= ~TIM_DIER_UIE;
                }
                else
                {
                    tx_current_bit = Tx_FrameBit(tx_bit_index);
                }
            }
        }
        else
        {
            DAC1->DHR12R1 = (uint16_t)DAC_MID_CODE;
            TIM6->CR1  &= ~TIM_CR1_CEN;
            TIM6->DIER &= ~TIM_DIER_UIE;
        }
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
