/*
 * vl53l0x.c  -  VL53L0X driver in plain C (port of Pololu vl53l0x-arduino,
 * which is based on ST's VL53L0X API STSW-IMG005 / UM2039). See vl53l0x.h.
 *
 * Comments in "quotes" are ST's / Pololu's original comments.
 */
#include "vl53l0x.h"
#include <stddef.h>

/* ---- Register map (names from ST API, values from Pololu VL53L0X.h) ---- */
#define SYSRANGE_START                              0x00
#define SYSTEM_SEQUENCE_CONFIG                      0x01
#define SYSTEM_INTERMEASUREMENT_PERIOD              0x04
#define SYSTEM_INTERRUPT_CONFIG_GPIO                0x0A
#define SYSTEM_INTERRUPT_CLEAR                      0x0B
#define RESULT_INTERRUPT_STATUS                     0x13
#define RESULT_RANGE_STATUS                         0x14
#define FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT 0x44
#define FINAL_RANGE_CONFIG_VALID_PHASE_LOW          0x47
#define FINAL_RANGE_CONFIG_VALID_PHASE_HIGH         0x48
#define MSRC_CONFIG_TIMEOUT_MACROP                  0x46
#define DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD         0x4E
#define DYNAMIC_SPAD_REF_EN_START_OFFSET            0x4F
#define PRE_RANGE_CONFIG_VCSEL_PERIOD               0x50
#define PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI          0x51
#define PRE_RANGE_CONFIG_VALID_PHASE_LOW            0x56
#define PRE_RANGE_CONFIG_VALID_PHASE_HIGH           0x57
#define MSRC_CONFIG_CONTROL                         0x60
#define FINAL_RANGE_CONFIG_VCSEL_PERIOD             0x70
#define FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI        0x71
#define GLOBAL_CONFIG_VCSEL_WIDTH                   0x32
#define ALGO_PHASECAL_LIM                           0x30
#define ALGO_PHASECAL_CONFIG_TIMEOUT                0x30
#define GPIO_HV_MUX_ACTIVE_HIGH                     0x84
#define VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV           0x89
#define I2C_SLAVE_DEVICE_ADDRESS                    0x8A
#define GLOBAL_CONFIG_SPAD_ENABLES_REF_0            0xB0
#define GLOBAL_CONFIG_REF_EN_START_SELECT           0xB6
#define IDENTIFICATION_MODEL_ID                     0xC0
#define OSC_CALIBRATE_VAL                           0xF8

/* "Decode VCSEL pulse period in PCLKs from register value" */
#define decodeVcselPeriod(reg_val)      ((uint8_t)(((reg_val) + 1) << 1))
#define encodeVcselPeriod(period_pclks) ((uint8_t)(((period_pclks) >> 1) - 1))
/* "Calculate macro period in nanoseconds from VCSEL period in PCLKs"
 * PLL_period_ps = 1655; macro_period_vclks = 2304 */
#define calcMacroPeriod(vcsel_period_pclks) ((((uint32_t)2304 * (vcsel_period_pclks) * 1655) + 500) / 1000)

typedef struct
{
    bool tcc, msrc, dss, pre_range, final_range;
} seq_enables_t;

typedef struct
{
    uint16_t pre_range_vcsel_period_pclks, final_range_vcsel_period_pclks;
    uint16_t msrc_dss_tcc_mclks, pre_range_mclks, final_range_mclks;
    uint32_t msrc_dss_tcc_us, pre_range_us, final_range_us;
} seq_timeouts_t;

/* ------------------------------------------------------------------ */
/* Low-level register access (wraps the platform functions)            */
/* ------------------------------------------------------------------ */
static void wr8(vl53l0x_t *d, uint8_t reg, uint8_t v)
{
    if (vl53l0x_plat_write(d->addr, reg, &v, 1) != 0) { d->i2c_errors++; }
}
static void wr16(vl53l0x_t *d, uint8_t reg, uint16_t v)
{
    uint8_t b[2] = {(uint8_t)(v >> 8), (uint8_t)v}; /* sensor is big-endian */
    if (vl53l0x_plat_write(d->addr, reg, b, 2) != 0) { d->i2c_errors++; }
}
static void wr32(vl53l0x_t *d, uint8_t reg, uint32_t v)
{
    uint8_t b[4] = {(uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
    if (vl53l0x_plat_write(d->addr, reg, b, 4) != 0) { d->i2c_errors++; }
}
static void wrMulti(vl53l0x_t *d, uint8_t reg, const uint8_t *src, uint8_t n)
{
    if (vl53l0x_plat_write(d->addr, reg, src, n) != 0) { d->i2c_errors++; }
}
static uint8_t rd8(vl53l0x_t *d, uint8_t reg)
{
    uint8_t v = 0;
    if (vl53l0x_plat_read(d->addr, reg, &v, 1) != 0) { d->i2c_errors++; }
    return v;
}
static uint16_t rd16(vl53l0x_t *d, uint8_t reg)
{
    uint8_t b[2] = {0, 0};
    if (vl53l0x_plat_read(d->addr, reg, b, 2) != 0) { d->i2c_errors++; }
    return (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
}
static void rdMulti(vl53l0x_t *d, uint8_t reg, uint8_t *dst, uint8_t n)
{
    if (vl53l0x_plat_read(d->addr, reg, dst, n) != 0) { d->i2c_errors++; }
}

/* timeout helpers */
static uint32_t s_t0;
static void startTimeout(void) { s_t0 = vl53l0x_plat_millis(); }
static bool timeoutExpired(const vl53l0x_t *d)
{
    return (d->io_timeout_ms > 0U) && ((vl53l0x_plat_millis() - s_t0) > d->io_timeout_ms);
}

/* ------------------------------------------------------------------ */
/* Timeout encode/decode (from ST API)                                 */
/* ------------------------------------------------------------------ */
static uint16_t decodeTimeout(uint16_t reg_val)
{
    /* "format: (LSByte * 2^MSByte) + 1" */
    return (uint16_t)((uint16_t)((reg_val & 0x00FFU) << ((reg_val & 0xFF00U) >> 8)) + 1U);
}
static uint16_t encodeTimeout(uint32_t timeout_mclks)
{
    uint32_t ls_byte = 0;
    uint16_t ms_byte = 0;
    if (timeout_mclks > 0U)
    {
        ls_byte = timeout_mclks - 1U;
        while ((ls_byte & 0xFFFFFF00U) > 0U)
        {
            ls_byte >>= 1;
            ms_byte++;
        }
        return (uint16_t)((ms_byte << 8) | (ls_byte & 0xFFU));
    }
    return 0;
}
static uint32_t timeoutMclksToMicroseconds(uint16_t timeout_period_mclks, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = calcMacroPeriod(vcsel_period_pclks);
    return ((timeout_period_mclks * macro_period_ns) + 500U) / 1000U;
}
static uint32_t timeoutMicrosecondsToMclks(uint32_t timeout_period_us, uint8_t vcsel_period_pclks)
{
    uint32_t macro_period_ns = calcMacroPeriod(vcsel_period_pclks);
    return (((timeout_period_us * 1000U) + (macro_period_ns / 2U)) / macro_period_ns);
}

static void getSequenceStepEnables(vl53l0x_t *d, seq_enables_t *e)
{
    uint8_t sc = rd8(d, SYSTEM_SEQUENCE_CONFIG);
    e->tcc         = (sc >> 4) & 0x1;
    e->dss         = (sc >> 3) & 0x1;
    e->msrc        = (sc >> 2) & 0x1;
    e->pre_range   = (sc >> 6) & 0x1;
    e->final_range = (sc >> 7) & 0x1;
}

static void getSequenceStepTimeouts(vl53l0x_t *d, const seq_enables_t *e, seq_timeouts_t *t)
{
    t->pre_range_vcsel_period_pclks = vl53l0x_get_vcsel_period(d, VL53L0X_VCSEL_PRE_RANGE);

    t->msrc_dss_tcc_mclks = (uint16_t)(rd8(d, MSRC_CONFIG_TIMEOUT_MACROP) + 1U);
    t->msrc_dss_tcc_us = timeoutMclksToMicroseconds(t->msrc_dss_tcc_mclks, (uint8_t)t->pre_range_vcsel_period_pclks);

    t->pre_range_mclks = decodeTimeout(rd16(d, PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI));
    t->pre_range_us = timeoutMclksToMicroseconds(t->pre_range_mclks, (uint8_t)t->pre_range_vcsel_period_pclks);

    t->final_range_vcsel_period_pclks = vl53l0x_get_vcsel_period(d, VL53L0X_VCSEL_FINAL_RANGE);
    t->final_range_mclks = decodeTimeout(rd16(d, FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI));
    if (e->pre_range)
    {
        t->final_range_mclks = (uint16_t)(t->final_range_mclks - t->pre_range_mclks);
    }
    t->final_range_us = timeoutMclksToMicroseconds(t->final_range_mclks, (uint8_t)t->final_range_vcsel_period_pclks);
}

static bool getSpadInfo(vl53l0x_t *d, uint8_t *count, bool *type_is_aperture)
{
    uint8_t tmp;
    wr8(d, 0x80, 0x01);
    wr8(d, 0xFF, 0x01);
    wr8(d, 0x00, 0x00);
    wr8(d, 0xFF, 0x06);
    wr8(d, 0x83, rd8(d, 0x83) | 0x04);
    wr8(d, 0xFF, 0x07);
    wr8(d, 0x81, 0x01);
    wr8(d, 0x80, 0x01);
    wr8(d, 0x94, 0x6b);
    wr8(d, 0x83, 0x00);
    startTimeout();
    while (rd8(d, 0x83) == 0x00)
    {
        if (timeoutExpired(d)) { return false; }
    }
    wr8(d, 0x83, 0x01);
    tmp = rd8(d, 0x92);
    *count = tmp & 0x7f;
    *type_is_aperture = (tmp >> 7) & 0x01;
    wr8(d, 0x81, 0x00);
    wr8(d, 0xFF, 0x06);
    wr8(d, 0x83, rd8(d, 0x83) & (uint8_t)~0x04);
    wr8(d, 0xFF, 0x01);
    wr8(d, 0x00, 0x01);
    wr8(d, 0xFF, 0x00);
    wr8(d, 0x80, 0x00);
    return true;
}

static bool performSingleRefCalibration(vl53l0x_t *d, uint8_t vhv_init_byte)
{
    wr8(d, SYSRANGE_START, (uint8_t)(0x01 | vhv_init_byte));
    startTimeout();
    while ((rd8(d, RESULT_INTERRUPT_STATUS) & 0x07) == 0)
    {
        if (timeoutExpired(d)) { return false; }
    }
    wr8(d, SYSTEM_INTERRUPT_CLEAR, 0x01);
    wr8(d, SYSRANGE_START, 0x00);
    return true;
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */
void vl53l0x_setup(vl53l0x_t *dev, uint8_t addr7, uint16_t timeout_ms)
{
    dev->addr = addr7;
    dev->io_timeout_ms = timeout_ms;
    dev->did_timeout = false;
    dev->i2c_errors = 0;
    dev->stop_variable = 0;
    dev->timing_budget_us = 0;
}

uint8_t vl53l0x_read_model_id(vl53l0x_t *dev)
{
    return rd8(dev, IDENTIFICATION_MODEL_ID);
}

void vl53l0x_set_address(vl53l0x_t *dev, uint8_t new_addr7)
{
    wr8(dev, I2C_SLAVE_DEVICE_ADDRESS, new_addr7 & 0x7F);
    dev->addr = new_addr7;
}

/* Init = ST's VL53L0X_DataInit() + VL53L0X_StaticInit() + VL53L0X_PerformRefCalibration().
 * Reference SPAD calibration is skipped (ST does it at the factory; UM2039). */
bool vl53l0x_init(vl53l0x_t *d, bool io_2v8)
{
    if (rd8(d, IDENTIFICATION_MODEL_ID) != 0xEE) { return false; } /* DS11555 Table 5 */

    /* VL53L0X_DataInit() begin */
    if (io_2v8)
    {
        /* "sensor uses 1V8 mode for I/O by default; switch to 2V8 mode" */
        wr8(d, VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, rd8(d, VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV) | 0x01);
    }
    wr8(d, 0x88, 0x00); /* "Set I2C standard mode" */

    wr8(d, 0x80, 0x01);
    wr8(d, 0xFF, 0x01);
    wr8(d, 0x00, 0x00);
    d->stop_variable = rd8(d, 0x91);
    wr8(d, 0x00, 0x01);
    wr8(d, 0xFF, 0x00);
    wr8(d, 0x80, 0x00);

    /* disable SIGNAL_RATE_MSRC (bit 1) and SIGNAL_RATE_PRE_RANGE (bit 4) limit checks */
    wr8(d, MSRC_CONFIG_CONTROL, rd8(d, MSRC_CONFIG_CONTROL) | 0x12);

    vl53l0x_set_signal_rate_limit(d, 25); /* 0.25 MCPS, ST default */
    wr8(d, SYSTEM_SEQUENCE_CONFIG, 0xFF);
    /* VL53L0X_DataInit() end */

    /* VL53L0X_StaticInit() begin */
    uint8_t spad_count;
    bool spad_type_is_aperture;
    if (!getSpadInfo(d, &spad_count, &spad_type_is_aperture)) { return false; }

    uint8_t ref_spad_map[6];
    rdMulti(d, GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    wr8(d, 0xFF, 0x01);
    wr8(d, DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00);
    wr8(d, DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
    wr8(d, 0xFF, 0x00);
    wr8(d, GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);

    uint8_t first_spad_to_enable = spad_type_is_aperture ? 12 : 0; /* 12 is the first aperture spad */
    uint8_t spads_enabled = 0;
    for (uint8_t i = 0; i < 48; i++)
    {
        if (i < first_spad_to_enable || spads_enabled == spad_count)
        {
            ref_spad_map[i / 8] &= (uint8_t)~(1U << (i % 8));
        }
        else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x1)
        {
            spads_enabled++;
        }
    }
    wrMulti(d, GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    /* VL53L0X_load_tuning_settings(): DefaultTuningSettings from ST vl53l0x_tuning.h */
    static const uint8_t tuning[][2] = {
        {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00}, {0x11, 0x00},
        {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00}, {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00},
        {0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03},
        {0x40, 0x83}, {0x46, 0x25}, {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00},
        {0x52, 0x96}, {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00}, {0x64, 0x00},
        {0x65, 0x00}, {0x66, 0xA0}, {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF},
        {0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00}, {0x78, 0x21}, {0xFF, 0x01},
        {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF}, {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40},
        {0x0E, 0x06}, {0x20, 0x1A}, {0x43, 0x40}, {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44},
        {0xFF, 0x01}, {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
        {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28}, {0x67, 0x00}, {0x70, 0x04},
        {0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00}, {0xFF, 0x01}, {0x0D, 0x01},
        {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8}, {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01},
        {0xFF, 0x00}, {0x80, 0x00},
    };
    for (size_t i = 0; i < sizeof(tuning) / sizeof(tuning[0]); i++)
    {
        wr8(d, tuning[i][0], tuning[i][1]);
    }

    /* "Set interrupt config to new sample ready" (VL53L0X_SetGpioConfig) */
    wr8(d, SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
    wr8(d, GPIO_HV_MUX_ACTIVE_HIGH, rd8(d, GPIO_HV_MUX_ACTIVE_HIGH) & (uint8_t)~0x10); /* active low */
    wr8(d, SYSTEM_INTERRUPT_CLEAR, 0x01);

    d->timing_budget_us = vl53l0x_get_timing_budget(d);

    /* "Disable MSRC and TCC by default" */
    wr8(d, SYSTEM_SEQUENCE_CONFIG, 0xE8);

    /* "Recalculate timing budget" */
    vl53l0x_set_timing_budget(d, d->timing_budget_us);
    /* VL53L0X_StaticInit() end */

    /* VL53L0X_PerformRefCalibration(): VHV then phase calibration */
    wr8(d, SYSTEM_SEQUENCE_CONFIG, 0x01);
    if (!performSingleRefCalibration(d, 0x40)) { return false; }
    wr8(d, SYSTEM_SEQUENCE_CONFIG, 0x02);
    if (!performSingleRefCalibration(d, 0x00)) { return false; }
    wr8(d, SYSTEM_SEQUENCE_CONFIG, 0xE8); /* "restore the previous Sequence Config" */

    return d->i2c_errors == 0;
}

/* Minimum return-signal rate to call a reading valid, in MCPS x100
 * (25 = 0.25 MCPS default). Lower = more range but more false readings. */
bool vl53l0x_set_signal_rate_limit(vl53l0x_t *d, uint16_t limit_mcps_x100)
{
    if (limit_mcps_x100 > 51199U) { return false; }
    /* Q9.7 fixed point: value * 128 */
    wr16(d, FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, (uint16_t)(((uint32_t)limit_mcps_x100 * 128U) / 100U));
    return true;
}

#define StartOverhead      1910U
#define EndOverhead        960U
#define MsrcOverhead       660U
#define TccOverhead        590U
#define DssOverhead        690U
#define PreRangeOverhead   660U
#define FinalRangeOverhead 550U

/* "Increasing the budget by a factor of N decreases the range measurement
 * standard deviation by a factor of sqrt(N). Defaults to about 33 ms; min 20 ms." */
bool vl53l0x_set_timing_budget(vl53l0x_t *d, uint32_t budget_us)
{
    seq_enables_t e;
    seq_timeouts_t t;
    uint32_t used = StartOverhead + EndOverhead;

    getSequenceStepEnables(d, &e);
    getSequenceStepTimeouts(d, &e, &t);

    if (e.tcc) { used += (t.msrc_dss_tcc_us + TccOverhead); }
    if (e.dss) { used += 2U * (t.msrc_dss_tcc_us + DssOverhead); }
    else if (e.msrc) { used += (t.msrc_dss_tcc_us + MsrcOverhead); }
    if (e.pre_range) { used += (t.pre_range_us + PreRangeOverhead); }

    if (e.final_range)
    {
        used += FinalRangeOverhead;
        if (used > budget_us) { return false; } /* "Requested timeout too big." */

        uint32_t final_range_timeout_us = budget_us - used;
        uint32_t final_range_timeout_mclks =
            timeoutMicrosecondsToMclks(final_range_timeout_us, (uint8_t)t.final_range_vcsel_period_pclks);
        if (e.pre_range) { final_range_timeout_mclks += t.pre_range_mclks; }

        wr16(d, FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, encodeTimeout(final_range_timeout_mclks));
        d->timing_budget_us = budget_us;
    }
    return true;
}

uint32_t vl53l0x_get_timing_budget(vl53l0x_t *d)
{
    seq_enables_t e;
    seq_timeouts_t t;
    uint32_t budget = StartOverhead + EndOverhead;

    getSequenceStepEnables(d, &e);
    getSequenceStepTimeouts(d, &e, &t);

    if (e.tcc) { budget += (t.msrc_dss_tcc_us + TccOverhead); }
    if (e.dss) { budget += 2U * (t.msrc_dss_tcc_us + DssOverhead); }
    else if (e.msrc) { budget += (t.msrc_dss_tcc_us + MsrcOverhead); }
    if (e.pre_range) { budget += (t.pre_range_us + PreRangeOverhead); }
    if (e.final_range) { budget += (t.final_range_us + FinalRangeOverhead); }

    d->timing_budget_us = budget;
    return budget;
}

/* VCSEL = the laser. A longer pulse period puts more light energy per pulse
 * -> more range, slower. Valid (even only): pre 12..18 (default 14),
 * final 8..14 (default 10). */
bool vl53l0x_set_vcsel_period(vl53l0x_t *d, vl53l0x_vcsel_t type, uint8_t period_pclks)
{
    uint8_t reg = encodeVcselPeriod(period_pclks);
    seq_enables_t e;
    seq_timeouts_t t;

    getSequenceStepEnables(d, &e);
    getSequenceStepTimeouts(d, &e, &t);

    if (type == VL53L0X_VCSEL_PRE_RANGE)
    {
        switch (period_pclks)
        {
            case 12: wr8(d, PRE_RANGE_CONFIG_VALID_PHASE_HIGH, 0x18); break;
            case 14: wr8(d, PRE_RANGE_CONFIG_VALID_PHASE_HIGH, 0x30); break;
            case 16: wr8(d, PRE_RANGE_CONFIG_VALID_PHASE_HIGH, 0x40); break;
            case 18: wr8(d, PRE_RANGE_CONFIG_VALID_PHASE_HIGH, 0x50); break;
            default: return false;
        }
        wr8(d, PRE_RANGE_CONFIG_VALID_PHASE_LOW, 0x08);
        wr8(d, PRE_RANGE_CONFIG_VCSEL_PERIOD, reg);

        uint16_t new_pre = (uint16_t)timeoutMicrosecondsToMclks(t.pre_range_us, period_pclks);
        wr16(d, PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, encodeTimeout(new_pre));

        uint16_t new_msrc = (uint16_t)timeoutMicrosecondsToMclks(t.msrc_dss_tcc_us, period_pclks);
        wr8(d, MSRC_CONFIG_TIMEOUT_MACROP, (new_msrc > 256U) ? 255U : (uint8_t)(new_msrc - 1U));
    }
    else
    {
        uint8_t ph_hi, vw, pto, plim;
        switch (period_pclks)
        {
            case 8:  ph_hi = 0x10; vw = 0x02; pto = 0x0C; plim = 0x30; break;
            case 10: ph_hi = 0x28; vw = 0x03; pto = 0x09; plim = 0x20; break;
            case 12: ph_hi = 0x38; vw = 0x03; pto = 0x08; plim = 0x20; break;
            case 14: ph_hi = 0x48; vw = 0x03; pto = 0x07; plim = 0x20; break;
            default: return false;
        }
        wr8(d, FINAL_RANGE_CONFIG_VALID_PHASE_HIGH, ph_hi);
        wr8(d, FINAL_RANGE_CONFIG_VALID_PHASE_LOW, 0x08);
        wr8(d, GLOBAL_CONFIG_VCSEL_WIDTH, vw);
        wr8(d, ALGO_PHASECAL_CONFIG_TIMEOUT, pto);
        wr8(d, 0xFF, 0x01);
        wr8(d, ALGO_PHASECAL_LIM, plim);
        wr8(d, 0xFF, 0x00);

        wr8(d, FINAL_RANGE_CONFIG_VCSEL_PERIOD, reg);

        uint32_t new_final = timeoutMicrosecondsToMclks(t.final_range_us, period_pclks);
        if (e.pre_range) { new_final += t.pre_range_mclks; }
        wr16(d, FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, encodeTimeout(new_final));
    }

    /* "Finally, the timing budget must be re-applied" */
    vl53l0x_set_timing_budget(d, d->timing_budget_us);

    /* "Perform the phase calibration. This is needed after changing on vcsel period." */
    uint8_t sc = rd8(d, SYSTEM_SEQUENCE_CONFIG);
    wr8(d, SYSTEM_SEQUENCE_CONFIG, 0x02);
    (void)performSingleRefCalibration(d, 0x00);
    wr8(d, SYSTEM_SEQUENCE_CONFIG, sc);
    return true;
}

uint8_t vl53l0x_get_vcsel_period(vl53l0x_t *d, vl53l0x_vcsel_t type)
{
    if (type == VL53L0X_VCSEL_PRE_RANGE)
    {
        return decodeVcselPeriod(rd8(d, PRE_RANGE_CONFIG_VCSEL_PERIOD));
    }
    return decodeVcselPeriod(rd8(d, FINAL_RANGE_CONFIG_VCSEL_PERIOD));
}

/* period_ms = 0: back-to-back (as fast as the timing budget allows).
 * period_ms > 0: one measurement every period_ms. */
void vl53l0x_start_continuous(vl53l0x_t *d, uint32_t period_ms)
{
    wr8(d, 0x80, 0x01);
    wr8(d, 0xFF, 0x01);
    wr8(d, 0x00, 0x00);
    wr8(d, 0x91, d->stop_variable);
    wr8(d, 0x00, 0x01);
    wr8(d, 0xFF, 0x00);
    wr8(d, 0x80, 0x00);

    if (period_ms != 0U)
    {
        uint16_t osc = rd16(d, OSC_CALIBRATE_VAL);
        if (osc != 0U) { period_ms *= osc; }
        wr32(d, SYSTEM_INTERMEASUREMENT_PERIOD, period_ms);
        wr8(d, SYSRANGE_START, 0x04); /* timed mode */
    }
    else
    {
        wr8(d, SYSRANGE_START, 0x02); /* back-to-back mode */
    }
}

void vl53l0x_stop_continuous(vl53l0x_t *d)
{
    wr8(d, SYSRANGE_START, 0x01);
    wr8(d, 0xFF, 0x01);
    wr8(d, 0x00, 0x00);
    wr8(d, 0x91, 0x00);
    wr8(d, 0x00, 0x01);
    wr8(d, 0xFF, 0x00);
}

bool vl53l0x_data_ready(vl53l0x_t *d)
{
    return (rd8(d, RESULT_INTERRUPT_STATUS) & 0x07) != 0;
}

/* Reads the full 12-byte result block at 0x14, decoded the way ST's
 * VL53L0X_GetRangingMeasurementData() does:
 *   [0]     range status   -> bits 6:3 = device status (11 = valid)
 *   [2..3]  effective SPAD return count (8.8 fixed point)
 *   [6..7]  signal rate,  MCPS in Q9.7
 *   [8..9]  ambient rate, MCPS in Q9.7
 *   [10..11] range in mm  (Pololu reads only this part) */
bool vl53l0x_read_result(vl53l0x_t *d, vl53l0x_result_t *out)
{
    uint8_t b[12];

    startTimeout();
    while (!vl53l0x_data_ready(d))
    {
        if (timeoutExpired(d))
        {
            d->did_timeout = true;
            return false;
        }
    }
    rdMulti(d, RESULT_RANGE_STATUS, b, 12);
    wr8(d, SYSTEM_INTERRUPT_CLEAR, 0x01);

    out->device_status = (uint8_t)((b[0] & 0x78) >> 3);
    out->spad_x256     = (uint16_t)((b[2] << 8) | b[3]);
    /* Q9.7 MCPS -> kcps: x * 1000 / 128 */
    out->signal_kcps   = (uint16_t)((((uint32_t)((b[6] << 8) | b[7])) * 1000U) / 128U);
    out->ambient_kcps  = (uint16_t)((((uint32_t)((b[8] << 8) | b[9])) * 1000U) / 128U);
    out->range_mm      = (uint16_t)((b[10] << 8) | b[11]);
    return true;
}

/*
 * ORIGINAL LICENCE (Pololu vl53l0x-arduino, LICENSE.txt)
 *
 * Copyright (c) 2017-2022 Pololu Corporation.  For more information, see
 * https://www.pololu.com/   https://forum.pololu.com/
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 *
 * Most of the functionality of this library is based on the VL53L0X API
 * provided by ST (STSW-IMG005), and some of the explanatory comments are quoted
 * or paraphrased from the API source code, API user manual (UM2039), and the
 * VL53L0X datasheet.
 */
