/*
 * sensors_d1.h - Safe Stop sensors for Senior Design Day (D1), ONE board.
 *
 * Everything runs on the motor FRDM (the one with the servo perfboard).
 * No CAN, no second board. Moving the ToF plug to the brain board is a D2 job;
 * the ToF pins below are the SAME header pins as the brain-board pin map v2,
 * so the ToF cable fits either board unchanged.
 *
 * PINS (UM12018 Rev 2.0: Table 17 = J1, Table 18 = J2, Table 21 = J8)
 *   Sensor            Signal   MCU pin  Header        Notes
 *   ----------------  -------  -------  ------------  ---------------------------------
 *   all 3 ToF         SDA      P4_0     J8-4 (=J2-18) LPI2C2, already muxed by pin_mux.c
 *   all 3 ToF         SCL      P4_1     J8-3 (=J2-20) LPI2C2, already muxed by pin_mux.c
 *   all 3 ToF         3V3/GND  -        J8-1 / J8-2
 *   ToF forward       XSHUT    P0_7     J8-8          ruler only (not a stop input)
 *   ToF side-left     XSHUT    P4_6     J8-5          stop input
 *   ToF side-right    XSHUT    P4_7     J8-7          stop input
 *   Ultrasonic LEFT   TRIG     P0_28    J2-2          ARD_D8, no jumper
 *   Ultrasonic LEFT   ECHO     P0_30    J1-10         ARD_D4, SJ2 default 1-2
 *   Ultrasonic RIGHT  TRIG     P0_31    J1-16         ARD_D7, no jumper
 *   Ultrasonic RIGHT  ECHO     P1_23    J1-8          ARD_D3, SJ1 default 1-2
 *   both ultrasonics  3V3/GND  -        J3-4 / J3-14  RCWL-1601 at 3.3 V, ECHO direct
 *
 * WHY ECHO MOVED (vs. the 11/30 wiring doc): ECHO used to be on P4_0/P4_1,
 * but on one board those pins are the ToF I2C bus. So ECHO goes to two plain
 * GPIO pins and the firmware times the pulse with the CPU cycle counter.
 */
#ifndef SENSORS_D1_H
#define SENSORS_D1_H

#include <stdint.h>
#include <stdbool.h>

/* ---------------- settings you may change ---------------- */
#define TOF_I2C_BAUD_HZ     100000u /* start slow on long wires (wiring doc); 400000 max (DS11555 sec 3.3) */
#define TOF_SIDE_TRIP_MM    80u     /* side ToF: closer than this = FREEZE (11/07 starting value)            */
#define TOF_SIDE_CLEAR_MM   100u    /* side ToF: must be farther than this to count as clear (hysteresis)    */
#define TOF_TRIP_COUNT      2u      /* readings in a row below trip before we believe it (~66 ms)            */
#define TOF_STALE_MS        500u    /* a side ToF silent this long = treated as a stop (fail-safe)           */
#define TOF_REINIT_MS       1000u   /* 12/02: re-address a silent ToF at most this often (auto recovery)     */
#define TOF_USE_SIDE_LEFT   1u      /* set 0 to ignore a sensor that false-trips (it still prints)           */
#define TOF_USE_SIDE_RIGHT  1u

#define US_FREEZE_CM        25u     /* 12/01: was 45. RCWL hears room echoes past ~30 cm, so freeze only on a real reach-in */
#define US_HOLD_CM          100u    /* ultrasonic: 45-100 cm = HOLD (finish this move, don't start the next) */
#define US_HOLD_ENABLE      0u      /* 12/01: was 1. 45-100 cm zone unreliable (room echoes 35-57 cm) */
#define US_TRIP_COUNT       2u      /* readings in a row inside a zone before we believe it                  */
#define US_GAP_MS           35u     /* time between pings (left/right alternate, so each sensor ~70 ms)      */
#define US_USE_LEFT         1u
#define US_USE_RIGHT        1u
#define SOUND_SPEED_M_S     343u    /* 20 C; 1 cm of distance = 58.3 us of echo (us_cone_test.c)             */

#define US_NONE_CM          255u    /* "nothing within range" */

/* ---------------- what the rest of the program sees ---------------- */
typedef enum
{
    SAFE_CLEAR = 0, /* nothing close: move normally                        */
    SAFE_HOLD,      /* someone 45-100 cm away: don't START a new move       */
    SAFE_FREEZE     /* someone close, or a sensor died: stop where you are  */
} safe_level_t;

typedef struct
{
    /* ToF: 0 = forward, 1 = side-left, 2 = side-right */
    bool     tof_present[3];
    uint16_t tof_mm[3];      /* last range, 0 if not valid            */
    bool     tof_valid[3];
    bool     tof_trip[3];    /* side sensors only                     */
    bool     tof_stale[3];
    /* Ultrasonic: 0 = left, 1 = right */
    uint8_t  us_cm[2];       /* US_NONE_CM = nothing within ~1 m      */
    bool     us_freeze[2];
    bool     us_hold[2];
    bool     us_busy[2];     /* ECHO was still high when we wanted to ping (wiring?) */
    safe_level_t level;
    char     reason[40];     /* why level is not CLEAR, for the printout */
} safe_status_t;

void     sensors_init(void);              /* pins, I2C, wakes the ToF one by one; prints what it found */
void     sensors_poll(void);              /* call often (every ~10-20 ms); takes up to ~10 ms         */
const safe_status_t *sensors_status(void);
void     sensors_print_line(void);        /* one status line on the debug UART                         */
uint32_t millis(void);                    /* 1 ms SysTick clock started by sensors_init()              */
void     sensors_use_ultrasonics(bool on);  /* 12/02: false on the brain board (no ultrasonics there)   */
uint32_t sensors_tof_recoveries(void);    /* 12/02: how many times a silent ToF was re-addressed          */

#endif
