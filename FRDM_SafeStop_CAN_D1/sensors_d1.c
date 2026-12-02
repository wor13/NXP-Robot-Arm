/*
 * sensors_d1.c - see sensors_d1.h for pins and settings.
 *
 * Built from code that already ran on hardware:
 *   ToF        = tof_cone_test.c (SDK lpi2c/polling_b2b/master) + the XSHUT
 *                wake-one-at-a-time start-up from integration tof_array.c
 *   Ultrasonic = us_cone_test.c (SDK ctimer/capture), but the ECHO pulse is
 *                timed by watching a plain GPIO pin with the CPU cycle counter
 *                (dxl_port_now / dxl_port_elapsed_us) instead of CTIMER capture,
 *                so ECHO can live on any free pin.
 */
#include <stdio.h>
#include <string.h>
#include "fsl_common.h"
#include "fsl_clock.h"
#include "fsl_port.h"
#include "fsl_gpio.h"
#include "fsl_lpi2c.h"
#include "fsl_debug_console.h"
#include "dxl_port.h"
#include "vl53l0x.h"
#include "sensors_d1.h"

#define TOF_I2C          LPI2C2
#define TOF_I2C_CLK_FREQ CLOCK_GetLPFlexCommClkFreq(2u)

/* ToF order: 0 forward, 1 side-left, 2 side-right */
static GPIO_Type *const k_xsGpio[3] = {GPIO0, GPIO4, GPIO4};
static PORT_Type *const k_xsPort[3] = {PORT0, PORT4, PORT4};
static const uint32_t k_xsPin[3]    = {7u, 6u, 7u};
static const uint8_t k_tofAddr[3]   = {0x30u, 0x31u, 0x32u};
static const char *const k_tofName[3] = {"forward", "side-left", "side-right"};

/* Ultrasonic order: 0 left, 1 right */
static GPIO_Type *const k_trigGpio[2] = {GPIO0, GPIO0};
static PORT_Type *const k_trigPort[2] = {PORT0, PORT0};
static const uint32_t k_trigPin[2]    = {28u, 31u};
static GPIO_Type *const k_echoGpio[2] = {GPIO0, GPIO1};
static PORT_Type *const k_echoPort[2] = {PORT0, PORT1};
static const uint32_t k_echoPin[2]    = {30u, 23u};
static bool k_usUse[2]                = {US_USE_LEFT != 0u, US_USE_RIGHT != 0u}; /* 12/02: not const, see sensors_use_ultrasonics() */

/* Echo windows. We only care about things closer than US_HOLD_CM, so we stop
 * listening a little after that distance: 110 cm * 58.3 us/cm = ~6.4 ms. */
#define US_RISE_TIMEOUT_US 3000u
#define US_LISTEN_US       ((US_HOLD_CM + 10u) * 2u * 10000u / SOUND_SPEED_M_S) /* round trip, us */

static vl53l0x_t s_tof[3];
static uint32_t s_tofStamp[3];
static uint8_t s_tofBelow[3], s_tofAbove[3];
static bool s_tofWanted[3];     /* 12/02: answered at power-up -> worth recovering if it goes silent */
static uint32_t s_tofLastFix;   /* 12/02: millis() of the last recovery attempt */
static uint32_t s_tofFixes;     /* 12/02: how many recovery attempts so far */
static uint8_t s_usIn[2], s_usHoldIn[2], s_usOut[2];
static uint8_t s_usNext;
static uint32_t s_usLastPing;
static safe_status_t s_st;

/* ---------------- 1 ms clock ---------------- */
static volatile uint32_t s_ms;

void SysTick_Handler(void)
{
    s_ms++;
}

uint32_t millis(void)
{
    return s_ms;
}

/* ---------------- hooks for vl53l0x.c (same as tof_cone_test.c) ---------------- */
uint32_t vl53l0x_plat_millis(void)
{
    return s_ms;
}

int vl53l0x_plat_write(uint8_t addr7, uint8_t reg, const uint8_t *data, uint8_t len)
{
    lpi2c_master_transfer_t xfer = {0};
    xfer.flags          = kLPI2C_TransferDefaultFlag;
    xfer.slaveAddress   = addr7;
    xfer.direction      = kLPI2C_Write;
    xfer.subaddress     = reg;
    xfer.subaddressSize = 1;
    xfer.data           = (void *)(uintptr_t)data;
    xfer.dataSize       = len;
    return (LPI2C_MasterTransferBlocking(TOF_I2C, &xfer) == kStatus_Success) ? 0 : -1;
}

int vl53l0x_plat_read(uint8_t addr7, uint8_t reg, uint8_t *data, uint8_t len)
{
    lpi2c_master_transfer_t xfer = {0};
    xfer.flags          = kLPI2C_TransferDefaultFlag;
    xfer.slaveAddress   = addr7;
    xfer.direction      = kLPI2C_Read;
    xfer.subaddress     = reg;
    xfer.subaddressSize = 1;
    xfer.data           = data;
    xfer.dataSize       = len;
    return (LPI2C_MasterTransferBlocking(TOF_I2C, &xfer) == kStatus_Success) ? 0 : -1;
}

/* ---------------- pins ---------------- */
static void set_gpio_pin(PORT_Type *port, uint32_t pin, bool pull_down)
{
    const port_pin_config_t cfg = {pull_down ? kPORT_PullDown : kPORT_PullDisable,
                                   kPORT_LowPullResistor,
                                   kPORT_FastSlewRate,
                                   kPORT_PassiveFilterDisable,
                                   kPORT_OpenDrainDisable,
                                   kPORT_LowDriveStrength,
                                   kPORT_MuxAlt0, /* Alt0 = plain GPIO */
                                   kPORT_InputBufferEnable, /* needed to READ the pin */
                                   kPORT_InputNormal,
                                   kPORT_UnlockRegister};
    PORT_SetPinConfig(port, pin, &cfg);
}

/* XSHUT: LOW = sensor held in reset. To let it run we switch the pin to INPUT
 * and the breakout's own pull-up raises it (never drive XSHUT high: it is a
 * 2.8 V pin on the bare VL53L0X, DS11555 pin description). Same as tof_array.c. */
static void xshut(uint8_t i, bool run)
{
    gpio_pin_config_t cfg = {run ? kGPIO_DigitalInput : kGPIO_DigitalOutput, 0u};
    GPIO_PinInit(k_xsGpio[i], k_xsPin[i], &cfg);
}

static void wait_ms(uint32_t ms)
{
    uint32_t t0 = s_ms;
    while ((s_ms - t0) < ms)
    {
    }
}

/* Bring ONE ToF out of reset, move it from 0x29 to its own address, start it.
 * Its XSHUT must be low (in reset) before this, and no other sensor may be
 * sitting at 0x29. Returns false (and puts it back in reset) if it fails. */
static bool tof_start(uint8_t i)
{
    xshut(i, true);
    wait_ms(5u); /* boot time 1.2 ms max (DS11555, tBOOT) */
    vl53l0x_setup(&s_tof[i], VL53L0X_ADDR_DEFAULT, 200u);
    if (vl53l0x_read_model_id(&s_tof[i]) != 0xEEu) /* DS11555 Table 5 */
    {
        PRINTF("[TOF] %s: NO answer at 0x29 (check XSHUT wire, 3V3, SDA/SCL)\r\n", k_tofName[i]);
        xshut(i, false); /* keep it off the bus */
        return false;
    }
    vl53l0x_set_address(&s_tof[i], k_tofAddr[i]);
    if (!vl53l0x_init(&s_tof[i], true))
    {
        PRINTF("[TOF] %s: init FAILED\r\n", k_tofName[i]);
        xshut(i, false);
        return false;
    }
    (void)vl53l0x_set_timing_budget(&s_tof[i], 33000u); /* default profile, ~33 ms per reading */
    vl53l0x_start_continuous(&s_tof[i], 0u);
    s_tofStamp[i] = s_ms;
    PRINTF("[TOF] %s: ok, address 0x%02X\r\n", k_tofName[i], k_tofAddr[i]);
    return true;
}

void sensors_init(void)
{
    (void)memset(&s_st, 0, sizeof(s_st));
    SysTick_Config(SystemCoreClock / 1000u); /* 1 ms tick */

    CLOCK_EnableClock(kCLOCK_Port0);
    CLOCK_EnableClock(kCLOCK_Port1);
    CLOCK_EnableClock(kCLOCK_Port4);
    CLOCK_EnableClock(kCLOCK_Gpio0);
    CLOCK_EnableClock(kCLOCK_Gpio1);
    CLOCK_EnableClock(kCLOCK_Gpio4);

    /* Ultrasonic pins. ECHO gets a pull-down so an unplugged sensor reads "no echo". */
    const gpio_pin_config_t outLow = {kGPIO_DigitalOutput, 0u};
    const gpio_pin_config_t in     = {kGPIO_DigitalInput, 0u};
    for (uint8_t u = 0; u < 2u; u++)
    {
        set_gpio_pin(k_trigPort[u], k_trigPin[u], false);
        GPIO_PinInit(k_trigGpio[u], k_trigPin[u], &outLow);
        set_gpio_pin(k_echoPort[u], k_echoPin[u], true);
        GPIO_PinInit(k_echoGpio[u], k_echoPin[u], &in);
        s_st.us_cm[u] = US_NONE_CM;
    }

    /* ToF. P4_0/P4_1 are already muxed as LPI2C2 (FC2_P0/P1, open drain + pull-up)
     * by pin_mux.c, and FlexComm 2 is already in "LPI2C + LPUART" mode (main.c),
     * so the servo UART (FC2_P2/P3) and this I2C bus share FlexComm 2. */
    lpi2c_master_config_t cfg;
    LPI2C_MasterGetDefaultConfig(&cfg);
    cfg.baudRate_Hz = TOF_I2C_BAUD_HZ;
    LPI2C_MasterInit(TOF_I2C, &cfg, TOF_I2C_CLK_FREQ);

    for (uint8_t i = 0; i < 3u; i++)
    {
        set_gpio_pin(k_xsPort[i], k_xsPin[i], false);
        xshut(i, false); /* all three in reset */
    }
    wait_ms(10u);

    /* Wake one at a time. All VL53L0X boot at 0x29 (DS11555 sec 3.3), so each
     * one is moved to its own address before the next is released. */
    for (uint8_t i = 0; i < 3u; i++)
    {
        s_st.tof_present[i] = tof_start(i);
        s_tofWanted[i]      = s_st.tof_present[i];
    }
    PRINTF("[US ] left  TRIG J2-2  ECHO J1-10 (%s)\r\n", k_usUse[0] ? "used" : "IGNORED");
    PRINTF("[US ] right TRIG J1-16 ECHO J1-8  (%s)\r\n", k_usUse[1] ? "used" : "IGNORED");
    s_usLastPing = s_ms;
}

/* ---------------- ToF ---------------- */
static void poll_tof(void)
{
    for (uint8_t i = 0; i < 3u; i++)
    {
        if (!s_st.tof_present[i])
        {
            continue;
        }
        if (vl53l0x_data_ready(&s_tof[i]))
        {
            vl53l0x_result_t r;
            if (vl53l0x_read_result(&s_tof[i], &r)) /* data is ready, so no waiting */
            {
                s_tofStamp[i]     = s_ms;
                s_st.tof_stale[i] = false;
                /* status 11 = range valid (same test as the cone logger); 8190+ = nothing seen */
                s_st.tof_valid[i] = (r.device_status == 11u) && (r.range_mm < 2000u);
                s_st.tof_mm[i]    = s_st.tof_valid[i] ? r.range_mm : 0u;
                if (i != 0u) /* side sensors: trip / clear with hysteresis */
                {
                    if (s_st.tof_valid[i] && (r.range_mm < TOF_SIDE_TRIP_MM))
                    {
                        s_tofAbove[i] = 0u;
                        if (++s_tofBelow[i] >= TOF_TRIP_COUNT)
                        {
                            s_tofBelow[i]    = TOF_TRIP_COUNT;
                            s_st.tof_trip[i] = true;
                        }
                    }
                    else if (!s_st.tof_valid[i] || (r.range_mm > TOF_SIDE_CLEAR_MM))
                    {
                        s_tofBelow[i] = 0u;
                        if (++s_tofAbove[i] >= TOF_TRIP_COUNT)
                        {
                            s_tofAbove[i]    = TOF_TRIP_COUNT;
                            s_st.tof_trip[i] = false;
                        }
                    }
                    else
                    {
                        /* between trip and clear: keep the old decision */
                    }
                }
            }
        }
        else if ((s_ms - s_tofStamp[i]) > TOF_STALE_MS)
        {
            s_st.tof_stale[i] = true; /* sensor stopped answering */
            s_st.tof_valid[i] = false;
        }
        else
        {
            /* measurement still running */
        }
    }
}

/* 12/02: automatic recovery. If 3V3/GND/SCL/SDA blips (loose crimp, bump),
 * every VL53L0X resets to the default address 0x29, and the code, which talks
 * to 0x30-0x32, never hears from them again until RESET. So: any sensor that
 * answered at power-up but has been silent for TOF_STALE_MS gets re-addressed,
 * at most once every TOF_REINIT_MS. Only the silent ones are touched; working
 * sensors keep running at their own addresses. While a sensor is silent it
 * still counts as a stop (stale), and after recovery a side sensor stays
 * "tripped" until TOF_TRIP_COUNT clear readings, so this can only make the arm
 * stop longer, never move sooner. */
static void tof_recover(void)
{
    uint8_t mask = 0u;
    for (uint8_t i = 0; i < 3u; i++)
    {
        if (s_tofWanted[i] && s_st.tof_stale[i])
        {
            mask |= (uint8_t)(1u << i);
        }
    }
    if ((mask == 0u) || ((s_ms - s_tofLastFix) < TOF_REINIT_MS))
    {
        return;
    }
    s_tofLastFix = s_ms;
    s_tofFixes++;
    PRINTF("[TOF] recovery #%u: re-addressing silent sensor(s)\r\n", s_tofFixes);
    for (uint8_t i = 0; i < 3u; i++) /* all silent ones into reset first, so only one at a time sits at 0x29 */
    {
        if ((mask & (1u << i)) != 0u)
        {
            xshut(i, false);
        }
    }
    wait_ms(10u);
    for (uint8_t i = 0; i < 3u; i++)
    {
        if ((mask & (1u << i)) != 0u)
        {
            if (tof_start(i))
            {
                s_st.tof_stale[i] = false;
                s_tofBelow[i]     = 0u;
                s_tofAbove[i]     = 0u;
                s_st.tof_trip[i]  = (i != 0u); /* side: stay stopped until it reads clear again */
            }
            /* else: still stale = still a stop; try again in TOF_REINIT_MS */
        }
    }
}

uint32_t sensors_tof_recoveries(void)
{
    return s_tofFixes;
}

/* ---------------- ultrasonic ---------------- */
/* One ping on sensor u. Blocks at most ~US_RISE_TIMEOUT_US + US_LISTEN_US (~9.5 ms).
 * Returns distance in cm, or US_NONE_CM if nothing within ~110 cm. */
static uint8_t ping(uint8_t u, bool *busy)
{
    *busy = false;
    if (GPIO_PinRead(k_echoGpio[u], k_echoPin[u]) != 0u)
    {
        *busy = true; /* ECHO still high from last time: sensor not ready (or ECHO shorted high) */
        return US_NONE_CM;
    }
    /* 10 us trigger pulse (HC-SR04 timing diagram: >= 10 us; RCWL-1601 same interface) */
    GPIO_PinWrite(k_trigGpio[u], k_trigPin[u], 1u);
    SDK_DelayAtLeastUs(10u, SystemCoreClock);
    GPIO_PinWrite(k_trigGpio[u], k_trigPin[u], 0u);

    uint32_t t0 = dxl_port_now();
    while (GPIO_PinRead(k_echoGpio[u], k_echoPin[u]) == 0u) /* wait for the burst to go out */
    {
        if (dxl_port_elapsed_us(t0) > US_RISE_TIMEOUT_US)
        {
            return US_NONE_CM; /* ECHO never rose: unplugged, or no power */
        }
    }
    uint32_t tRise = dxl_port_now();
    while (GPIO_PinRead(k_echoGpio[u], k_echoPin[u]) != 0u) /* echo pulse: high until the sound comes back */
    {
        if (dxl_port_elapsed_us(tRise) > US_LISTEN_US)
        {
            return US_NONE_CM; /* nothing within ~110 cm: don't wait for the far wall */
        }
    }
    uint32_t us = dxl_port_elapsed_us(tRise);
    /* d = t * c / 2: t in us, c in m/s -> d_cm = t_us * c / 20000 */
    uint32_t cm = (us * SOUND_SPEED_M_S + 10000u) / 20000u;
    if (cm < 2u)
    {
        return US_NONE_CM; /* shorter than the 2 cm minimum range = noise */
    }
    return (cm > 254u) ? 254u : (uint8_t)cm;
}

static void poll_us(void)
{
    if ((s_ms - s_usLastPing) < US_GAP_MS)
    {
        return; /* let the last ping's echoes die out first */
    }
    uint8_t u = s_usNext;
    s_usNext  = (uint8_t)(1u - s_usNext); /* left, right, left, ... */
    if (!k_usUse[u])
    {
        return;
    }
    s_usLastPing = s_ms;
    bool busy;
    uint8_t cm      = ping(u, &busy);
    s_st.us_busy[u] = busy;
    if (busy)
    {
        return; /* keep the old reading */
    }
    s_st.us_cm[u] = cm;

    bool inFreeze = (cm < US_FREEZE_CM);
    bool inHold   = (US_HOLD_ENABLE != 0u) && !inFreeze && (cm < US_HOLD_CM);
    if (inFreeze)
    {
        s_usOut[u]    = 0u;
        s_usHoldIn[u] = 0u;
        if (++s_usIn[u] >= US_TRIP_COUNT)
        {
            s_usIn[u]        = US_TRIP_COUNT;
            s_st.us_freeze[u] = true;
            s_st.us_hold[u]   = false;
        }
    }
    else if (inHold)
    {
        s_usOut[u] = 0u;
        s_usIn[u]  = 0u;
        if (++s_usHoldIn[u] >= US_TRIP_COUNT)
        {
            s_usHoldIn[u]     = US_TRIP_COUNT;
            s_st.us_hold[u]   = true;
            s_st.us_freeze[u] = false;
        }
    }
    else
    {
        s_usIn[u]     = 0u;
        s_usHoldIn[u] = 0u;
        if (++s_usOut[u] >= US_TRIP_COUNT)
        {
            s_usOut[u]        = US_TRIP_COUNT;
            s_st.us_freeze[u] = false;
            s_st.us_hold[u]   = false;
        }
    }
}

/* ---------------- combine into one decision ---------------- */
void sensors_poll(void)
{
    poll_tof();
    tof_recover();
    poll_us();

    static const char *const usName[2] = {"US-left", "US-right"};
    static const bool tofUse[3]        = {false, TOF_USE_SIDE_LEFT != 0u, TOF_USE_SIDE_RIGHT != 0u};
    safe_level_t lvl                   = SAFE_CLEAR;
    s_st.reason[0]                     = '\0';

    for (uint8_t i = 1; i < 3u; i++)
    {
        if (!tofUse[i] || !s_st.tof_present[i])
        {
            continue;
        }
        if (s_st.tof_stale[i])
        {
            lvl = SAFE_FREEZE;
            (void)snprintf(s_st.reason, sizeof(s_st.reason), "ToF %s not answering", k_tofName[i]);
        }
        else if (s_st.tof_trip[i])
        {
            lvl = SAFE_FREEZE;
            (void)snprintf(s_st.reason, sizeof(s_st.reason), "ToF %s %u mm", k_tofName[i], s_st.tof_mm[i]);
        }
        else
        {
            /* clear */
        }
    }
    for (uint8_t u = 0; u < 2u; u++)
    {
        if (!k_usUse[u])
        {
            continue;
        }
        if (s_st.us_freeze[u])
        {
            lvl = SAFE_FREEZE;
            (void)snprintf(s_st.reason, sizeof(s_st.reason), "%s %u cm", usName[u], s_st.us_cm[u]);
        }
        else if (s_st.us_hold[u] && (lvl == SAFE_CLEAR))
        {
            lvl = SAFE_HOLD;
            (void)snprintf(s_st.reason, sizeof(s_st.reason), "%s %u cm (hold zone)", usName[u], s_st.us_cm[u]);
        }
        else
        {
            /* clear */
        }
    }
    s_st.level = lvl;
}

/* 12/02: the brain board (TEST_MODE 9) has no ultrasonics wired, so it turns them off. */
void sensors_use_ultrasonics(bool on)
{
    k_usUse[0] = on && (US_USE_LEFT != 0u);
    k_usUse[1] = on && (US_USE_RIGHT != 0u);
    s_st.us_freeze[0] = false;
    s_st.us_freeze[1] = false;
    s_st.us_hold[0]   = false;
    s_st.us_hold[1]   = false;
}

const safe_status_t *sensors_status(void)
{
    return &s_st;
}

static void print_tof(const char *tag, uint8_t i)
{
    if (!s_st.tof_present[i])
    {
        PRINTF(" %s=--", tag);
    }
    else if (s_st.tof_stale[i])
    {
        PRINTF(" %s=DEAD", tag);
    }
    else if (!s_st.tof_valid[i])
    {
        PRINTF(" %s=far", tag);
    }
    else
    {
        PRINTF(" %s=%umm%s", tag, s_st.tof_mm[i], s_st.tof_trip[i] ? "!" : "");
    }
}

void sensors_print_line(void)
{
    static const char *const lvlName[3] = {"CLEAR ", "HOLD  ", "FREEZE"};
    PRINTF("S t=%u %s", millis(), lvlName[s_st.level]);
    print_tof("ToF-F", 0u);
    print_tof("ToF-L", 1u);
    print_tof("ToF-R", 2u);
    for (uint8_t u = 0; u < 2u; u++)
    {
        const char *tag = (u == 0u) ? "US-L" : "US-R";
        if (s_st.us_busy[u])
        {
            PRINTF(" %s=BUSY", tag);
        }
        else if (s_st.us_cm[u] == US_NONE_CM)
        {
            PRINTF(" %s=far", tag);
        }
        else
        {
            PRINTF(" %s=%ucm%s", tag, s_st.us_cm[u], s_st.us_freeze[u] ? "!" : (s_st.us_hold[u] ? "~" : ""));
        }
    }
    if (s_st.level != SAFE_CLEAR)
    {
        PRINTF("  <- %s", s_st.reason);
    }
    PRINTF("\r\n");
}
