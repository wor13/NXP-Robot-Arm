/*
 * dxl_step1_main.c  -  Step 1 test program: servo driver vs. a fake servo.
 *
 * Built on top of the SDK example "lpflexcomm_interrupt_transfer"
 * (its pin_mux.c, hardware_init.c, app.h and reconfig.cmake are reused as-is).
 *
 * Output: COM4 at 115200 (MCU-Link VCOM = debug console on FC4).
 *
 * Wiring (USB unplugged while wiring):
 *   J1-4  (driver TX, P4_2)   ->  J2-6  (fake servo RX, P0_27)
 *   J2-10 (fake servo TX, P0_26) -> J1-2 (driver RX, P4_3)
 *
 * STEP 2 (breadboard bus) version, 11/05. Same files as step1_dxl except:
 *   - TEST_MODE 2 now also holds TX_EN HIGH, so the flood reaches the bus.
 *   - TEST_MODE 3 is new: talk to REAL servos, read only (nothing is written,
 *     so no joint can move). Set REAL_IDS to the servos on the bus.
 *   - fake_servo.c: 20 us reply delay + ignores status packets (needed on a
 *     one-wire bus, see the comments there).
 *
 * Pick what the program does with TEST_MODE:
 *   0 = self-test (part A, no wires needed) + live tests (part B) + 10 Hz status lines
 *   1 = TX_EN check: J1-6 high 5 s, low 5 s, repeat   (multimeter on J1-6)
 *   2 = flood: TX_EN held HIGH and driver TX sends one byte value nonstop
 *       (0x55 = a clean 500 kHz square wave on J1-4 and on the bus)
 *   3 = REAL servos, read only: ping each ID in REAL_IDS, then 1000 reads of
 *       the first one, then a 1 Hz status line with every ID's position
 *   4 = FIRST MOVE: MOVE_ID out by MOVE_DELTA and back 3 times, slowly, then torque off
 *   5 = SYNC WRITE MOVE: every ID in REAL_IDS moves together from one packet
 *       (1st ID +MOVE_DELTA, 2nd ID -MOVE_DELTA), 3 times, then torque off
 *   6 = TEACH AND REPLAY: torque off, you pose the arm (REST, then TARGET),
 *       then it moves REST -> TARGET -> REST by itself and holds REST
 *   7 = SAFE STOP DEMO (12/01): teach up to 8 poses with the keyboard (or use
 *       SAVED_POSES), then loop them forever while the side ToF, ultrasonics
 *       and servo bus health can FREEZE the arm; auto-resume after 3 s clear.
 *       Sensor pins and thresholds: sensors_d1.h
 *   8 = SENSORS ONLY (12/01): no servo moves, prints every sensor 5x a second.
 *       Run this first after wiring.
 *   9 = BRAIN BOARD (12/02): the SECOND FRDM. Reads the 3 ToF and sends a
 *       Safe Stop flag frame over CAN-FD every 100 ms (and at once when it
 *       changes). No servos, no ultrasonics. The motor FRDM runs TEST_MODE 7
 *       with USE_CAN_STOP 1. Frames: can_d1.h
 */
#define TEST_MODE  9
#define REAL_IDS   {11u, 12u, 13u, 1u, 2u, 3u} /* stage 5: {11u}   whole arm: {11u, 12u, 13u, 1u, 2u, 3u} */
#define MOVE_ID       11u /* TEST_MODE 4: joint to move (11 = base, turns sideways) */
#define MOVE_DELTA    200u /* TEST_MODE 4: how far, in counts (4096 = 1 turn, so 200 = ~18 deg) */
#define MOVE_VELOCITY 20u  /* TEST_MODE 4: x 0.229 rev/min = ~4.6 rpm, slow */
#define DXL_ADDR_PROFILE_VELOCITY 112u /* 4 bytes, X-series table; check vs xl430 PDF */
#define FLOOD_BYTE 0x55u /* used by TEST_MODE 2: try 0x00, 0x55, 0xFF */
#define TEACH_VELOCITY   20u   /* TEST_MODE 6: x 0.229 rev/min = ~4.6 rpm, slow */
#define TEACH_TOL        25u   /* TEST_MODE 6: "arrived" = within 25 counts (~2 deg) */
#define TEACH_TIMEOUT_MS 15000u /* TEST_MODE 6: give up waiting after 15 s per move */

/* ---- TEST_MODE 8 settings (Sensors Only, 12/01) ---- */
#define SENSOR_PRINT_MS  200u   /* print sensor status every 200 ms */
/* ---- TEST_MODE 7 settings (Safe Stop demo, 12/01) - restored 12/01 ---- */
#define DEMO_VELOCITY    20u    /* x 0.229 rev/min = ~4.6 rpm. Slow = short stopping distance */
#define RESUME_CLEAR_MS  3000u  /* auto-resume after 3 s all clear (11/06 decision) */
#define POSE_PAUSE_MS    500u   /* pause at each pose */
#define HOLD_AT_END_MS   4000u  /* pause at the last pose (holding the ring up) */
#define REST_PAUSE_MS    3000u  /* pause back at REST before the next cycle */

#define MOVE_TIMEOUT_MS  20000u /* give up on a move after 20 s of moving (frozen time not counted) */
#define STATUS_PRINT_MS  200u   /* one sensor status line every 200 ms */
#define MAX_POSES        8u
/* ---- CAN settings (12/02) ---- */
/* TEST_MODE 7 on the MOTOR board: 1 = also FREEZE when the brain board's CAN
 * flag says FREEZE, or when no brain frame arrives for 300 ms (link lost =
 * fail-safe, 11/06 decision). 0 = the one-board demo exactly as on 12/01. */
#define USE_CAN_STOP     1   /* 12/02: set 1 on the MOTOR board for the two-board CAN test */
#define CAN_PRINT_MS     1000u  /* one CAN status line per second */
/* Skip teaching: set to 1 and paste the 2 lines TEST_MODE 7 prints after teaching. */
#define USE_SAVED_POSES  0
#define SAVED_POSE_COUNT 2
#define SAVED_POSES {{2048u, 2048u, 2048u, 2048u, 2048u, 2048u}, {2048u, 2048u, 2048u, 2048u, 2048u, 2048u}}

#include <string.h>
#include "board.h"
#include "app.h"
#include "fsl_debug_console.h"
#include "fsl_lpflexcomm.h"
#include "fsl_lpuart.h"

#include "dxl_protocol.h"
#include "dxl_port.h"
#include "dxl.h"
#include "fake_servo.h"
#include "sensors_d1.h" /* 12/01: Safe Stop sensors (TEST_MODE 7 and 8) */
#include "can_d1.h"     /* 12/02: CAN-FD Safe Stop flag (TEST_MODE 7 and 9) */
#include <stdio.h>      /* snprintf */

#define BUS_BAUD 1000000u /* OMX bus speed, measured 10/8 (Power_Comms_Lab_Tests.xlsx) */
#define SERVO_ID 1u       /* wrist XL330 since the 10/15 swap */

#if TEST_MODE == 0
/* Everything from here down to the matching #endif is only needed for the
 * self-tests. In TEST_MODE 1 or 2 these functions would never be called, and
 * the SDK builds with -Wall -Werror (arch/arm/configuration/common.cmake), so
 * "defined but not used" would stop the build. #if leaves them out instead. */
static uint32_t s_pass = 0, s_fail = 0;

static void check(bool ok, const char *name)
{
    PRINTF("  [%s] %s\r\n", ok ? "PASS" : "FAIL", name);
    if (ok)
    {
        s_pass++;
    }
    else
    {
        s_fail++;
    }
}

static void print_bytes(const char *label, const uint8_t *b, uint16_t n)
{
    PRINTF("    %s:", label);
    for (uint16_t i = 0; i < n; i++)
    {
        PRINTF(" %02X", b[i]);
    }
    PRINTF("\r\n");
}

static bool same(const uint8_t *a, const uint8_t *b, uint16_t n)
{
    return memcmp(a, b, n) == 0;
}

/* Feed a whole byte array to a fresh parser, return the result. */
static dxl_parse_result_t parse_all(const uint8_t *b, uint16_t n, dxl_packet_t *out)
{
    dxl_parser_t p;
    dxl_parser_reset(&p);
    dxl_parse_result_t r = DXL_PARSE_BUSY;
    for (uint16_t i = 0; i < n && r == DXL_PARSE_BUSY; i++)
    {
        r = dxl_parser_feed(&p, b[i], out);
    }
    return r;
}

/* =========================================================================
 * PART A - pure logic vs. the ROBOTIS manual. No wires, no UART.
 * Every "manual_..." array is copied from the Protocol 2.0 PDF example.
 * (The PDF's text sometimes cuts the last bytes off the table rows; look at
 *  the page itself to see them.)
 * ========================================================================= */
static void part_a(void)
{
    uint8_t out[DXL_MAX_PACKET];
    uint16_t n;
    dxl_packet_t pkt;

    PRINTF("\r\n--- Part A: packets vs. ROBOTIS manual ---\r\n");

    /* A1: Ping ID 1 (P2 p.12, Example 1). CRC must be 19 4E. */
    static const uint8_t manual_ping[] = {0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01, 0x19, 0x4E};
    check(dxl_crc(0, manual_ping, 8) == 0x4E19u, "A1 CRC of Ping = 0x4E19 (sent as 19 4E)");

    n = dxl_build_instruction(1, DXL_INST_PING, NULL, 0, out, sizeof(out));
    print_bytes("built ", out, n);
    check(n == sizeof(manual_ping) && same(out, manual_ping, n), "A2 build Ping ID1 == manual p.12");

    /* A3: Read 4 bytes at 132 (Present Position) from ID 1 (P2 p.15) */
    static const uint8_t manual_read[] = {0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x07, 0x00,
                                          0x02, 0x84, 0x00, 0x04, 0x00, 0x1D, 0x15};
    uint8_t rp[4];
    dxl_put_u16(&rp[0], 132);
    dxl_put_u16(&rp[2], 4);
    n = dxl_build_instruction(1, DXL_INST_READ, rp, 4, out, sizeof(out));
    check(n == sizeof(manual_read) && same(out, manual_read, n), "A3 build Read 132/4 == manual p.15");

    /* A4: Write 512 to Goal Position 116 on ID 1 (P2 p.16) */
    static const uint8_t manual_write[] = {0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x09, 0x00, 0x03,
                                           0x74, 0x00, 0x00, 0x02, 0x00, 0x00, 0xCA, 0x89};
    uint8_t wp[6];
    dxl_put_u16(&wp[0], 116);
    dxl_put_u32(&wp[2], 512);
    n = dxl_build_instruction(1, DXL_INST_WRITE, wp, 6, out, sizeof(out));
    check(n == sizeof(manual_write) && same(out, manual_write, n), "A4 build Write 116=512 == manual p.16");

    /* A5: Sync Write 150 to ID1, 170 to ID2 at 116 (P2 p.27-28) */
    static const uint8_t manual_sync[] = {0xFF, 0xFF, 0xFD, 0x00, 0xFE, 0x11, 0x00, 0x83, 0x74, 0x00, 0x04, 0x00,
                                          0x01, 0x96, 0x00, 0x00, 0x00, 0x02, 0xAA, 0x00, 0x00, 0x00, 0x82, 0x87};
    uint8_t sp[14] = {0x74, 0x00, 0x04, 0x00, 0x01, 0, 0, 0, 0, 0x02, 0, 0, 0, 0};
    dxl_put_u32(&sp[5], 150);
    dxl_put_u32(&sp[10], 170);
    n = dxl_build_instruction(DXL_BROADCAST_ID, DXL_INST_SYNC_WRITE, sp, 14, out, sizeof(out));
    check(n == sizeof(manual_sync) && same(out, manual_sync, n), "A5 build Sync Write == manual p.28");

    /* A6: parse the manual's Ping reply: model 1030, firmware 38 (P2 p.12) */
    static const uint8_t manual_ping_status[] = {0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x07, 0x00,
                                                 0x55, 0x00, 0x06, 0x04, 0x26, 0x65, 0x5D};
    dxl_parse_result_t r = parse_all(manual_ping_status, sizeof(manual_ping_status), &pkt);
    check(r == DXL_PARSE_DONE && pkt.id == 1u && pkt.instr == DXL_INST_STATUS && pkt.error == 0u &&
              pkt.n_params == 3u && dxl_get_u16(&pkt.params[0]) == 1030u && pkt.params[2] == 38u,
          "A6 parse Ping status -> model 1030, fw 38");

    /* A7: parse the manual's Read reply: Present Position = 166 (P2 p.15) */
    static const uint8_t manual_read_status[] = {0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x08, 0x00, 0x55,
                                                 0x00, 0xA6, 0x00, 0x00, 0x00, 0x8C, 0xC0};
    r = parse_all(manual_read_status, sizeof(manual_read_status), &pkt);
    check(r == DXL_PARSE_DONE && pkt.n_params == 4u && dxl_get_u32(pkt.params) == 166u,
          "A7 parse Read status -> 166");

    /* A8: same packet with ONE byte damaged must be rejected */
    uint8_t bad[sizeof(manual_read_status)];
    memcpy(bad, manual_read_status, sizeof(bad));
    bad[9] ^= 0x01; /* flip one bit of the data, like noise would */
    r = parse_all(bad, sizeof(bad), &pkt);
    check(r == DXL_PARSE_CRC_ERROR, "A8 one flipped bit -> CRC error");

    /* A9: junk before the header must be skipped (receive step 1, P2 p.11) */
    uint8_t junk[3 + sizeof(manual_ping_status)] = {0x12, 0xFF, 0x00};
    memcpy(&junk[3], manual_ping_status, sizeof(manual_ping_status));
    r = parse_all(junk, sizeof(junk), &pkt);
    check(r == DXL_PARSE_DONE && pkt.params[2] == 38u, "A9 junk before header is ignored");

    /* A10: the fake servo's reply builder must make the manual's exact bytes */
    uint8_t pp[3] = {0x06, 0x04, 0x26};
    n = dxl_build_status(1, 0, pp, 3, out, sizeof(out));
    check(n == sizeof(manual_ping_status) && same(out, manual_ping_status, n),
          "A10 build Ping status == manual p.12");
}

/* =========================================================================
 * PART B - live, over the two jumper wires, at 1 Mbps.
 * ========================================================================= */
static void part_b(void)
{
    dxl_result_t r;
    uint16_t model = 0;
    uint8_t fw     = 0;
    uint32_t v     = 0;
    const dxl_stats_t *st = dxl_get_stats();

    PRINTF("\r\n--- Part B: driver (LPUART2) <-> fake servo (LPUART1) at %u bps ---\r\n", BUS_BAUD);

    r = dxl_ping(SERVO_ID, &model, &fw);
    PRINTF("    ping -> %s, model %u, fw %u, round trip %u us\r\n", dxl_result_str(r), model, fw,
           st->last_rtt_us);
    check(r == DXL_OK && model == 1030u && fw == 38u, "B1 Ping ID1");

    r = dxl_read_u32(SERVO_ID, DXL_ADDR_PRESENT_POSITION, &v);
    PRINTF("    read present position -> %s, %u (rtt %u us)\r\n", dxl_result_str(r), v, st->last_rtt_us);
    check(r == DXL_OK && v == 166u, "B2 Read Present Position = 166");

    r = dxl_write_u32(SERVO_ID, DXL_ADDR_GOAL_POSITION, 2048u);
    check(r == DXL_OK && fake_servo_get_goal_position() == 2048u, "B3 Write Goal Position 2048 (fake got it)");
    r = dxl_read_u32(SERVO_ID, DXL_ADDR_GOAL_POSITION, &v);
    check(r == DXL_OK && v == 2048u, "B4 Read back Goal Position = 2048");

    uint8_t ids[1]  = {SERVO_ID};
    uint32_t val[1] = {1000u};
    r = dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, ids, val, 1);
    SDK_DelayAtLeastUs(500u, SystemCoreClock); /* no reply to wait for, so give the fake time to finish */
    check(r == DXL_OK && fake_servo_get_goal_position() == 1000u, "B5 Sync Write 1000 (fake got it)");

    r = dxl_ping(2u, NULL, NULL);
    PRINTF("    ping ID2 (nobody there) -> %s\r\n", dxl_result_str(r));
    check(r == DXL_ERR_TIMEOUT, "B6 Ping missing ID -> TIMEOUT");
    dxl_clear_bus_fault();

    /* B7: bus fault after N = 3 failures in a row */
    fake_servo_set_silent(true);
    for (int i = 1; i <= 3; i++)
    {
        r = dxl_ping(SERVO_ID, NULL, NULL);
        PRINTF("    silent ping %d -> %s, fails in a row = %u, bus_fault = %u\r\n", i, dxl_result_str(r),
               st->consecutive_fails, st->bus_fault);
    }
    check(st->bus_fault, "B7 3 timeouts -> BUS FAULT");
    fake_servo_set_silent(false);
    r = dxl_ping(SERVO_ID, NULL, NULL);
    check(r == DXL_OK && st->bus_fault, "B8 servo back, fault stays latched until cleared");
    dxl_clear_bus_fault();
    check(!st->bus_fault, "B9 fault cleared");

    /* B10: 1000 transactions in a row, timing statistics */
    uint32_t fails = 0, rtt_min = 0xFFFFFFFFu, rtt_max = 0, rtt_sum = 0;
    for (uint32_t i = 0; i < 1000u; i++)
    {
        fake_servo_set_present_position(i);
        r = dxl_read_u32(SERVO_ID, DXL_ADDR_PRESENT_POSITION, &v);
        if (r != DXL_OK || v != i)
        {
            fails++;
            continue;
        }
        uint32_t t = st->last_rtt_us;
        rtt_sum += t;
        rtt_min = (t < rtt_min) ? t : rtt_min;
        rtt_max = (t > rtt_max) ? t : rtt_max;
    }
    PRINTF("    1000 reads: %u failed, round trip min/avg/max = %u/%u/%u us\r\n", fails, rtt_min,
           (1000u - fails) ? rtt_sum / (1000u - fails) : 0u, rtt_max);
    PRINTF("    overruns %u, dropped %u, fake CRC errors %u\r\n", dxl_port_overruns(), dxl_port_dropped(),
           fake_servo_crc_errors());
    check(fails == 0u && dxl_port_overruns() == 0u, "B10 1000 reads, no failures, no overruns");
}
#endif /* TEST_MODE == 0 */

#if TEST_MODE == 6
/* ---- TEST_MODE 6 helpers (teach and replay, 11/22) ---- */
static const uint8_t s_ids[] = REAL_IDS;
#define N_IDS ((uint8_t)sizeof(s_ids))

/* Read every ID's present position. Returns false if any read fails. */
static bool read_all(uint32_t *pos)
{
    bool ok = true;
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        if (dxl_read_u32(s_ids[k], DXL_ADDR_PRESENT_POSITION, &pos[k]) != DXL_OK)
        {
            ok = false;
            dxl_clear_bus_fault();
        }
    }
    return ok;
}

static void print_all(const char *tag, const uint32_t *pos)
{
    PRINTF("  %s", tag);
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        PRINTF("  ID%u=%u", (uint32_t)s_ids[k], pos[k]);
    }
    PRINTF("\r\n");
}

/* Countdown while printing live positions once a second, then capture. */
static bool capture_pose(const char *what, uint32_t seconds, uint32_t *pose)
{
    uint32_t live[N_IDS];
    PRINTF("\r\n>>> %s Capturing in %u s.\r\n", what, seconds);
    for (uint32_t s = seconds; s > 0u; s--)
    {
        if (read_all(live))
        {
            char tag[12];
            tag[0] = (char)('0' + (s / 10u) % 10u);
            tag[1] = (char)('0' + s % 10u);
            tag[2] = ' ';
            tag[3] = 's';
            tag[4] = '\0';
            print_all(tag, live);
        }
        SDK_DelayAtLeastUs(1000000u, SystemCoreClock);
    }
    if (!read_all(pose))
    {
        PRINTF("Stopping: a servo did not answer while capturing.\r\n");
        return false;
    }
    print_all("CAPTURED:", pose);
    return true;
}

/* One sync write to 'goal', then wait until every joint is within TEACH_TOL
 * counts of its goal (or TEACH_TIMEOUT_MS passes). Prints every 200 ms. */
static void go_to(const char *name, uint32_t *goal)
{
    uint32_t pos[N_IDS];
    dxl_result_t r = dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, s_ids, goal, N_IDS);
    PRINTF("\r\n>>> Moving to %s (one sync write packet -> %s)\r\n", name, dxl_result_str(r));
    for (uint32_t t = 0; t <= TEACH_TIMEOUT_MS; t += 200u)
    {
        SDK_DelayAtLeastUs(200000u, SystemCoreClock);
        if (!read_all(pos))
        {
            continue;
        }
        bool there = true;
        for (uint8_t k = 0; k < N_IDS; k++)
        {
            int32_t d = (int32_t)pos[k] - (int32_t)goal[k];
            if (d > (int32_t)TEACH_TOL || d < -(int32_t)TEACH_TOL)
            {
                there = false;
            }
        }
        PRINTF("    t=%u ms", t + 200u);
        for (uint8_t k = 0; k < N_IDS; k++)
        {
            PRINTF("  ID%u=%u", (uint32_t)s_ids[k], pos[k]);
        }
        PRINTF("\r\n");
        if (there)
        {
            PRINTF("  reached %s (all within %u counts)\r\n", name, TEACH_TOL);
            return;
        }
    }
    PRINTF("  NOTE: not all joints within %u counts after %u ms (gripper or a loaded joint may stop short)\r\n",
           TEACH_TOL, TEACH_TIMEOUT_MS);
}
#endif /* TEST_MODE == 6 */

#if TEST_MODE == 7
/* ---- TEST_MODE 7 helpers: SAFE STOP DEMO (12/01) ----------------------------
 * Same teach-and-replay idea as TEST_MODE 6, plus Safe Stop:
 *   - every ~10-20 ms the sensors are polled (sensors_d1.c)
 *   - FREEZE (side ToF < 8 cm, ultrasonic < 45 cm, a side ToF dead, or servo
 *     bus fault = 3 failed reads in a row): every joint's goal is set to where it
 *     is RIGHT NOW (one sync write packet), so the arm stops and holds there.
 *     Torque stays ON, so nothing drops.
 *   - RESUME: automatically after RESUME_CLEAR_MS of all-clear (11/06 decision:
 *     auto restart after 3 s clear), by re-sending the goal it was going to.
 *   - HOLD (ultrasonic 45-100 cm): the current move finishes, the next one
 *     waits until the zone is empty. */
static const uint8_t s_ids[] = REAL_IDS;
#define N_IDS ((uint8_t)sizeof(s_ids))
static uint32_t s_poses[MAX_POSES][sizeof(s_ids)];
static uint8_t s_nPoses;
static uint32_t s_lastPos[sizeof(s_ids)];
static uint32_t s_freezes;
static uint32_t s_lastPrint;

/* Read every ID's present position into pos[]. Unlike TEST_MODE 6 this does
 * NOT clear the bus-fault latch: 3 failed reads in a row must reach Safe Stop. */
static bool read_all7(uint32_t *pos)
{
    bool ok = true;
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        if (dxl_read_u32(s_ids[k], DXL_ADDR_PRESENT_POSITION, &pos[k]) != DXL_OK)
        {
            ok     = false;
            pos[k] = s_lastPos[k]; /* keep the last good value */
        }
    }
    return ok;
}

static void print_pose(const char *tag, const uint32_t *pos)
{
    PRINTF("  %s", tag);
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        PRINTF("  ID%u=%u", (uint32_t)s_ids[k], pos[k]);
    }
    PRINTF("\r\n");
}

/* ---- CAN (12/02): what we last heard from the brain board ---- */
static bool s_frozenNow;          /* true while freeze_and_wait() is holding the arm */
#if USE_CAN_STOP
static bool s_canSeen;            /* got at least one brain frame since power-up */
static uint32_t s_canLastRx;      /* millis() of the last brain frame */
static uint8_t s_canFlags;        /* byte 0 of the last brain frame */
static uint16_t s_canMm[3];       /* side-left, side-right, forward (mm, 65535 = no reading) */
static uint32_t s_canRxCount, s_canLastTx, s_canLastPrint;
static uint8_t s_canSeq;
static char s_canWhy[64];

/* Read any new brain frame; send our own state every 100 ms. Never waits. */
static void can_service(void)
{
    uint8_t d[8];
    while (can_d1_receive8(d))
    {
        s_canSeen   = true;
        s_canLastRx = millis();
        s_canFlags  = d[0];
        s_canMm[0]  = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
        s_canMm[1]  = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
        s_canMm[2]  = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
        s_canRxCount++;
    }
    if ((millis() - s_canLastTx) >= CAN_D1_PERIOD_MS)
    {
        uint8_t m[8] = {s_frozenNow ? 1u : 0u, s_canSeq, (uint8_t)s_freezes, 0u, 0u, 0u, 0u, 0u};
        if (can_d1_send8(CAN_D1_ID_MOTOR_STATE, m))
        {
            s_canSeq++;
        }
        s_canLastTx = millis(); /* try again in 100 ms either way */
    }
}

/* true + a reason if the CAN side says stop */
static bool can_says_freeze(const char **why)
{
    if (!s_canSeen)
    {
        *why = "CAN: no frame from brain board yet";
        return true;
    }
    if ((millis() - s_canLastRx) > CAN_D1_TIMEOUT_MS)
    {
        *why = "CAN link lost (no brain frame for 300 ms)";
        return true;
    }
    if ((s_canFlags & CAN_D1_FLAG_FREEZE) != 0u)
    {
        (void)snprintf(s_canWhy, sizeof(s_canWhy), "CAN STOP flag from brain (ToF L=%u R=%u mm)",
                       (unsigned)s_canMm[0], (unsigned)s_canMm[1]);
        *why = s_canWhy;
        return true;
    }
    return false;
}

static void can_print_line(void)
{
    uint8_t tec, rec, st;
    can_d1_errors(&tec, &rec, &st);
    PRINTF("C link=%s flag=%s ToF-L=%u ToF-R=%u ToF-F=%u rx=%u TEC=%u REC=%u state=%u\r\n",
           !s_canSeen ? "NONE" : (((millis() - s_canLastRx) > CAN_D1_TIMEOUT_MS) ? "LOST" : "ok"),
           ((s_canFlags & CAN_D1_FLAG_FREEZE) != 0u) ? "FREEZE" : "clear", (uint32_t)s_canMm[0],
           (uint32_t)s_canMm[1], (uint32_t)s_canMm[2], s_canRxCount, (uint32_t)tec, (uint32_t)rec, (uint32_t)st);
}
#endif /* USE_CAN_STOP */

/* Sensors + a status line every STATUS_PRINT_MS */
static void poll_and_print(void)
{
    sensors_poll();
#if USE_CAN_STOP
    can_service();
    if ((millis() - s_canLastPrint) >= CAN_PRINT_MS)
    {
        s_canLastPrint = millis();
        can_print_line();
    }
#endif
    if ((millis() - s_lastPrint) >= STATUS_PRINT_MS)
    {
        s_lastPrint = millis();
        sensors_print_line();
    }
}

static bool must_freeze(const char **why)
{
    const safe_status_t *st = sensors_status();
    if (dxl_get_stats()->bus_fault)
    {
        *why = "servo bus fault (3 failed reads)";
        return true;
    }
    if (st->level == SAFE_FREEZE)
    {
        *why = st->reason;
        return true;
    }
#if USE_CAN_STOP
    if (can_says_freeze(why))
    {
        return true;
    }
#endif
    return false;
}

/* 12/02: a new move may start only when the local sensors are CLEAR and
 * nothing (incl. CAN) asks for a freeze. */
static bool may_start(const char **why)
{
    if (must_freeze(why))
    {
        return false;
    }
    if (sensors_status()->level != SAFE_CLEAR)
    {
        *why = sensors_status()->reason;
        return false;
    }
    return true;
}

/* Stop where we are, then wait for RESUME_CLEAR_MS of all-clear. */
static void freeze_and_wait(const char *why)
{
    uint32_t here[sizeof(s_ids)];
    uint32_t tDetect = millis();
    (void)read_all7(here); /* failed reads fall back to the last good position */
    dxl_result_t r = dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, s_ids, here, N_IDS);
    s_freezes++;
    s_frozenNow = true;
    PRINTF("\r\n>>> FREEZE #%u at t=%u ms: %s  (hold-here packet %s, %u ms after detection)\r\n", s_freezes,
           tDetect, why, dxl_result_str(r), millis() - tDetect);
    print_pose("frozen at:", here);

    uint32_t clearSince = millis();
    bool wasClear       = false;
    while (1)
    {
        poll_and_print();
        if (dxl_get_stats()->bus_fault)
        {
            /* Try the bus again: clear the latch, then a good read of every servo counts as recovered. */
            dxl_clear_bus_fault();
            if (!read_all7(here))
            {
                wasClear = false;
                SDK_DelayAtLeastUs(20000u, SystemCoreClock);
                continue;
            }
        }
        const char *dummy;
        if (must_freeze(&dummy))
        {
            wasClear = false;
        }
        else if (!wasClear)
        {
            wasClear   = true;
            clearSince = millis();
            PRINTF(">>> all clear, resuming in %u s if it stays clear\r\n", RESUME_CLEAR_MS / 1000u);
        }
        else if ((millis() - clearSince) >= RESUME_CLEAR_MS)
        {
            PRINTF(">>> RESUME at t=%u ms\r\n", millis());
            s_frozenNow = false;
            return;
        }
        else
        {
            /* counting the clear time */
        }
    }
}

/* Wait ms milliseconds while still watching the sensors (arm is standing still). */
static void safe_pause(uint32_t ms)
{
    uint32_t t0 = millis();
    while ((millis() - t0) < ms)
    {
        poll_and_print();
    }
}

/* Move to goal[] with Safe Stop watching the whole way. */
static void safe_move(const char *name, const uint32_t *goal)
{
    const char *why;

    /* Don't START a move while anything is in the FREEZE or HOLD zone
     * (12/02: or the CAN flag / link says stop). */
    if (!may_start(&why))
    {
        PRINTF(">>> waiting to start %s: %s\r\n", name, why);
        while (!may_start(&why))
        {
            poll_and_print();
        }
    }

    dxl_result_t r = dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, s_ids, goal, N_IDS);
    PRINTF("\r\n>>> Moving to %s (sync write %s)\r\n", name, dxl_result_str(r));

    uint32_t moveTime = 0u, lastCheck = millis(), stillFor = 0u;
    uint32_t prev[sizeof(s_ids)];
    (void)memcpy(prev, s_lastPos, sizeof(prev));

    while (1)
    {
        poll_and_print();
        if (must_freeze(&why))
        {
            freeze_and_wait(why);
            r = dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, s_ids, goal, N_IDS); /* carry on to the same goal */
            PRINTF("    re-sent goal %s (%s)\r\n", name, dxl_result_str(r));
            lastCheck = millis();
            stillFor  = 0u;
            continue;
        }
        if ((millis() - lastCheck) < 100u)
        {
            continue;
        }
        moveTime += millis() - lastCheck;
        lastCheck = millis();

        uint32_t pos[sizeof(s_ids)];
        if (!read_all7(pos))
        {
            continue; /* a failed read; 3 in a row becomes a bus fault -> freeze above */
        }
        (void)memcpy(s_lastPos, pos, sizeof(pos));

        bool there = true, still = true;
        int32_t worst = 0;
        for (uint8_t k = 0; k < N_IDS; k++)
        {
            int32_t d = (int32_t)pos[k] - (int32_t)goal[k];
            d         = (d < 0) ? -d : d;
            worst     = (d > worst) ? d : worst;
            there     = there && (d <= (int32_t)TEACH_TOL);
            int32_t m = (int32_t)pos[k] - (int32_t)prev[k];
            still     = still && (m <= 2) && (m >= -2);
        }
        (void)memcpy(prev, pos, sizeof(pos));
        stillFor = still ? (stillFor + 100u) : 0u;

        if (there)
        {
            PRINTF("    reached %s\r\n", name);
            return;
        }
        if ((stillFor >= 500u) && (moveTime > 800u))
        {
            /* Nothing moving for 0.5 s: e.g. the gripper is squeezing a ring and
             * can't reach its taught number. Count that as arrived. */
            PRINTF("    settled at %s (worst joint %d counts from goal)\r\n", name, worst);
            return;
        }
        if (moveTime > MOVE_TIMEOUT_MS)
        {
            PRINTF("    NOTE: %s not reached after %u ms (worst joint %d counts off)\r\n", name, MOVE_TIMEOUT_MS,
                   worst);
            return;
        }
    }
}

#if !USE_SAVED_POSES
/* Teach: torque off, you pose the arm, 's' saves a pose, 'd' = done. */
static void teach_poses(void)
{
    uint8_t off = 0u;
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        (void)dxl_write(s_ids[k], DXL_ADDR_TORQUE_ENABLE, &off, 1u);
    }
    PRINTF("\r\n=== TEACH: torque is OFF. Support the arm with one hand. ===\r\n");
    PRINTF("  Pose the arm, then type in this terminal:\r\n");
    PRINTF("    s = save this pose (first pose = REST, max %u)\r\n", MAX_POSES);
    PRINTF("    p = print where the arm is now\r\n");
    PRINTF("    d = done (needs at least 2 poses)\r\n");
    PRINTF("  The demo goes pose 1 -> 2 -> ... -> last, waits, then comes back the same way.\r\n");
    PRINTF("  Example to hold a ring: REST, above ring (open), at ring (open), closed on ring, lifted.\r\n");

    s_nPoses = 0u;
    while (1)
    {
        int ch = GETCHAR();
        uint32_t pos[sizeof(s_ids)];
        if ((ch == 's') || (ch == 'S'))
        {
            if (s_nPoses >= MAX_POSES)
            {
                PRINTF("  already %u poses, press d\r\n", MAX_POSES);
            }
            else if (read_all7(pos))
            {
                (void)memcpy(s_poses[s_nPoses], pos, sizeof(pos));
                (void)memcpy(s_lastPos, pos, sizeof(pos));
                s_nPoses++;
                char tag[16];
                (void)snprintf(tag, sizeof(tag), "SAVED %u:", s_nPoses);
                print_pose(tag, pos);
            }
            else
            {
                PRINTF("  a servo did not answer, pose NOT saved, try again\r\n");
                dxl_clear_bus_fault();
            }
        }
        else if ((ch == 'p') || (ch == 'P'))
        {
            if (!read_all7(pos))
            {
                dxl_clear_bus_fault();
            }
            print_pose("now:", pos);
        }
        else if (((ch == 'd') || (ch == 'D')) && (s_nPoses >= 2u))
        {
            break;
        }
        else
        {
            /* ignore other keys */
        }
    }

    /* Print a line you can paste above, so next time you can skip teaching. */
    PRINTF("\r\n--- To reuse these poses: paste the 2 lines below over SAVED_POSES / SAVED_POSE_COUNT,\r\n");
    PRINTF("--- set USE_SAVED_POSES to 1, and rebuild.\r\n");
    PRINTF("#define SAVED_POSE_COUNT %u\r\n#define SAVED_POSES {", s_nPoses);
    for (uint8_t i = 0; i < s_nPoses; i++)
    {
        PRINTF("{");
        for (uint8_t k = 0; k < N_IDS; k++)
        {
            PRINTF("%uu%s", s_poses[i][k], (k + 1u < N_IDS) ? ", " : "");
        }
        PRINTF("}%s", (i + 1u < s_nPoses) ? ", " : "");
    }
    PRINTF("}\r\n---\r\n");
}
#endif /* !USE_SAVED_POSES */

/* Torque on exactly where the arm is (goal = present, so no jump). */
static void torque_on_here(void)
{
    uint32_t now[sizeof(s_ids)], vel[sizeof(s_ids)];
    uint8_t on = 1u;
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        vel[k] = DEMO_VELOCITY;
    }
    if (!read_all7(now))
    {
        dxl_clear_bus_fault();
    }
    (void)memcpy(s_lastPos, now, sizeof(now));
    (void)dxl_sync_write_u32(DXL_ADDR_PROFILE_VELOCITY, s_ids, vel, N_IDS);
    (void)dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, s_ids, now, N_IDS);
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        dxl_result_t r = dxl_write(s_ids[k], DXL_ADDR_TORQUE_ENABLE, &on, 1u);
        PRINTF("  ID %u TORQUE ON -> %s\r\n", (uint32_t)s_ids[k], dxl_result_str(r));
    }
}
#endif /* TEST_MODE == 7 */

int main(void)
{
    BOARD_InitHardware(); /* clocks, pins (incl. FC1 + FC2 pins), debug console */

    /* Put FlexComm 1 and 2 in the combined "LPUART + LPI2C" persona.
     * This only works because reconfig.cmake defines
     * LPFLEXCOMM_INIT_NOT_USED_IN_DRIVER=1, so LPUART_Init won't switch it back. */
    LP_FLEXCOMM_Init(1u, LP_FLEXCOMM_PERIPH_LPI2CAndLPUART);
    LP_FLEXCOMM_Init(2u, LP_FLEXCOMM_PERIPH_LPI2CAndLPUART);

    PRINTF("\r\n==== Step 1: DYNAMIXEL driver vs fake servo (TEST_MODE %d) ====\r\n", TEST_MODE);
    PRINTF("core clock %u Hz, FC1 clk %u Hz, FC2 clk %u Hz\r\n", SystemCoreClock, CLOCK_GetLPFlexCommClkFreq(1u),
           CLOCK_GetLPFlexCommClkFreq(2u));

#if TEST_MODE >= 3
    /* Real servos only: the fake servo must stay OFF, or it would answer as
     * ID 1 too and collide with the real wrist servo (ID 1). */
    bool ok_fake = true;
#else
    bool ok_fake = fake_servo_init(SERVO_ID, BUS_BAUD);
#endif
    bool ok_port = dxl_port_init(BUS_BAUD);
    dxl_init();
    PRINTF("fake servo UART init: %s, driver UART init: %s\r\n", ok_fake ? "ok" : "FAILED", ok_port ? "ok" : "FAILED");
    if (!ok_fake || !ok_port)
    {
        PRINTF("Stopping: a UART would not start (baud rate not possible from this clock?)\r\n");
        while (1)
        {
        }
    }

#if TEST_MODE == 1
    PRINTF("TX_EN test: measure J1-6 to GND. HIGH ~3.3 V for 5 s, then LOW ~0 V for 5 s.\r\n");
    while (1)
    {
        dxl_port_force_tx_en(true);
        PRINTF("  TX_EN HIGH\r\n");
        SDK_DelayAtLeastUs(5000000u, SystemCoreClock);
        dxl_port_force_tx_en(false);
        PRINTF("  TX_EN LOW\r\n");
        SDK_DelayAtLeastUs(5000000u, SystemCoreClock);
    }
#elif TEST_MODE == 2
    PRINTF("Flood test: sending 0x%02X nonstop on J1-4. Read the DC voltage on J1-4.\r\n", FLOOD_BYTE);
    uint8_t blk[64];
    memset(blk, FLOOD_BYTE, sizeof(blk));
    dxl_port_force_tx_en(true); /* step 2: switch the TX buffer on so the bytes reach the bus */
    while (1)
    {
        (void)LPUART_WriteBlocking(LPUART2, blk, sizeof(blk));
    }
#elif TEST_MODE == 3
    /* REAL servos, READ ONLY. Nothing below writes to a servo, so Torque
     * Enable stays at its power-up value 0 (xl430 doc, Control Table address 64)
     * and no joint can move. You CAN turn a joint by hand and watch the
     * position number change. */
    static const uint8_t ids[] = REAL_IDS;
    const uint32_t n_ids       = (uint32_t)sizeof(ids);
    const dxl_stats_t *st      = dxl_get_stats();

    PRINTF("Real-servo test, READ ONLY, %u ID(s) at %u bps\r\n", n_ids, BUS_BAUD);
    for (uint32_t k = 0; k < n_ids; k++)
    {
        uint16_t model = 0;
        uint8_t fw     = 0;
        dxl_result_t r = dxl_ping(ids[k], &model, &fw);
        /* model: XL430-W250 = 1060, XL330-M288 = 1200 (ROBOTIS docs, Control Table address 0) */
        PRINTF("  ping ID %u -> %s, model %u, fw %u, round trip %u us\r\n", (uint32_t)ids[k], dxl_result_str(r),
               (uint32_t)model, (uint32_t)fw, st->last_rtt_us);
        dxl_clear_bus_fault(); /* one missing ID shouldn't stop the others */
    }

    /* 1000 reads of the first ID: is the link reliable, and how fast? */
    uint32_t v = 0, fails = 0, rtt_min = 0xFFFFFFFFu, rtt_max = 0, rtt_sum = 0;
    for (uint32_t i = 0; i < 1000u; i++)
    {
        dxl_result_t r = dxl_read_u32(ids[0], DXL_ADDR_PRESENT_POSITION, &v);
        if (r != DXL_OK)
        {
            fails++;
            dxl_clear_bus_fault();
            continue;
        }
        uint32_t t = st->last_rtt_us;
        rtt_sum += t;
        rtt_min = (t < rtt_min) ? t : rtt_min;
        rtt_max = (t > rtt_max) ? t : rtt_max;
    }
    PRINTF("  ID %u, 1000 reads: %u failed, round trip min/avg/max = %u/%u/%u us, overruns %u\r\n",
           (uint32_t)ids[0], fails, rtt_min, (1000u - fails) ? rtt_sum / (1000u - fails) : 0u, rtt_max,
           dxl_port_overruns());

    /* Then once a second: every ID's present position (0-4095 = one turn). */
    uint32_t n = 0;
    while (1)
    {
        PRINTF("P,%u", n++);
        for (uint32_t k = 0; k < n_ids; k++)
        {
            dxl_result_t r = dxl_read_u32(ids[k], DXL_ADDR_PRESENT_POSITION, &v);
            if (r == DXL_OK)
            {
                PRINTF(",ID%u=%u", (uint32_t)ids[k], v);
            }
            else
            {
                PRINTF(",ID%u=%s", (uint32_t)ids[k], dxl_result_str(r));
                dxl_clear_bus_fault();
            }
        }
        PRINTF("\r\n");
        SDK_DelayAtLeastUs(1000000u, SystemCoreClock);
    }
#elif TEST_MODE == 4
    /* FIRST MOVE TEST (11/10). One joint, small and slow, then torque off.
     * ID 11 = base (joint 1) turns left/right, so gravity can't drop it when
     * torque goes off at the end. Keep a hand near the 12 V plug anyway.
     * Addresses: Torque Enable 64, Goal Position 116, Present Position 132,
     * Return Delay 9 (dxl.h). Profile Velocity 112 = from the X-series
     * control table (xl430 e-Manual), NOT yet checked against our PDF. */
    const uint8_t id = MOVE_ID;
    uint32_t p0 = 0, v = 0;
    uint8_t rd = 0, on = 1u, off = 0u;

    dxl_result_t r = dxl_ping(id, NULL, NULL);
    PRINTF("Move test, ID %u: ping %s\r\n", (uint32_t)id, dxl_result_str(r));
    r = dxl_read(id, DXL_ADDR_RETURN_DELAY_TIME, 1u, &rd);
    PRINTF("  Return Delay Time = %u -> %u us (%s)\r\n", (uint32_t)rd, 2u * (uint32_t)rd, dxl_result_str(r));
    r = dxl_read_u32(id, DXL_ADDR_PRESENT_POSITION, &p0);
    PRINTF("  start position = %u (%s)\r\n", p0, dxl_result_str(r));
    if (r != DXL_OK || p0 < MOVE_DELTA || p0 > 4095u - MOVE_DELTA)
    {
        PRINTF("Stopping: no reply, or joint too close to the end of its range.\r\n");
        while (1)
        {
        }
    }

    /* 1) Slow speed. Without this the servo jumps to the goal at full speed. */
    r = dxl_write_u32(id, DXL_ADDR_PROFILE_VELOCITY, MOVE_VELOCITY);
    PRINTF("  profile velocity %u -> %s\r\n", MOVE_VELOCITY, dxl_result_str(r));
    /* 2) Goal = where it is now, so turning torque on causes no jump. */
    r = dxl_write_u32(id, DXL_ADDR_GOAL_POSITION, p0);
    PRINTF("  goal = start -> %s\r\n", dxl_result_str(r));
    /* 3) Torque on: the motor now holds the joint. */
    r = dxl_write(id, DXL_ADDR_TORQUE_ENABLE, &on, 1u);
    PRINTF("  TORQUE ON -> %s\r\n", dxl_result_str(r));

    /* 4) Out by MOVE_DELTA and back, 3 times. Print position every 100 ms. */
    for (uint32_t cycle = 0; cycle < 3u && r == DXL_OK; cycle++)
    {
        for (uint32_t leg = 0; leg < 2u; leg++)
        {
            uint32_t goal = (leg == 0u) ? (p0 + MOVE_DELTA) : p0;
            r = dxl_write_u32(id, DXL_ADDR_GOAL_POSITION, goal);
            PRINTF("  cycle %u: goal %u -> %s\r\n", cycle + 1u, goal, dxl_result_str(r));
            for (uint32_t t = 0; t < 20u; t++) /* 2 s */
            {
                if (dxl_read_u32(id, DXL_ADDR_PRESENT_POSITION, &v) == DXL_OK)
                {
                    PRINTF("    t=%u ms pos=%u\r\n", t * 100u, v);
                }
                SDK_DelayAtLeastUs(100000u, SystemCoreClock);
            }
        }
    }

    /* 5) Torque off: the joint goes free again. */
    r = dxl_write(id, DXL_ADDR_TORQUE_ENABLE, &off, 1u);
    PRINTF("  TORQUE OFF -> %s\r\nMove test done.\r\n", dxl_result_str(r));
    while (1)
    {
    }
#elif TEST_MODE == 5
    /* SYNC WRITE MOVE TEST (11/18). Every ID in REAL_IDS moves at the same
     * time from ONE packet. Sync Write goes to the broadcast ID 0xFE, so no
     * servo replies (Protocol 2.0 doc, Sync Write). Servos at even positions
     * in the list go +MOVE_DELTA, odd ones go -MOVE_DELTA, to show that one
     * packet carries a different goal for each servo.
     * Addresses (xl330 doc control table): Torque Enable 64 (1 byte),
     * Profile Velocity 112 (4), Goal Position 116 (4), Present Position 132 (4). */
    static const uint8_t ids[] = REAL_IDS;
    const uint8_t n_ids        = (uint8_t)sizeof(ids);
    uint32_t start[sizeof(ids)];
    uint32_t goal[sizeof(ids)];
    uint32_t vel[sizeof(ids)];
    uint8_t on = 1u, off = 0u;
    dxl_result_t r = DXL_OK;

    PRINTF("Sync Write move test, %u servos\r\n", (uint32_t)n_ids);
    for (uint8_t k = 0; k < n_ids; k++)
    {
        r = dxl_read_u32(ids[k], DXL_ADDR_PRESENT_POSITION, &start[k]);
        PRINTF("  ID %u start position = %u (%s)\r\n", (uint32_t)ids[k], start[k], dxl_result_str(r));
        if (r != DXL_OK || start[k] < MOVE_DELTA || start[k] > 4095u - MOVE_DELTA)
        {
            PRINTF("Stopping: no reply, or ID %u too close to the end of its range.\r\n", (uint32_t)ids[k]);
            while (1)
            {
            }
        }
        vel[k] = MOVE_VELOCITY;
    }

    /* 1) Slow speed for all, in one Sync Write packet. */
    r = dxl_sync_write_u32(DXL_ADDR_PROFILE_VELOCITY, ids, vel, n_ids);
    PRINTF("  sync write profile velocity %u -> %s\r\n", MOVE_VELOCITY, dxl_result_str(r));
    /* 2) Goal = where each one is now, so torque on causes no jump. */
    r = dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, ids, start, n_ids);
    PRINTF("  sync write goal = start -> %s\r\n", dxl_result_str(r));
    /* 3) Torque on, one servo at a time (1-byte value; our sync helper is 4-byte only). */
    for (uint8_t k = 0; k < n_ids; k++)
    {
        r = dxl_write(ids[k], DXL_ADDR_TORQUE_ENABLE, &on, 1u);
        PRINTF("  ID %u TORQUE ON -> %s\r\n", (uint32_t)ids[k], dxl_result_str(r));
    }

    /* 4) Out and back 3 times. ONE packet per leg moves every servo. */
    for (uint32_t cycle = 0; cycle < 3u && r == DXL_OK; cycle++)
    {
        for (uint32_t leg = 0; leg < 2u; leg++)
        {
            for (uint8_t k = 0; k < n_ids; k++)
            {
                if (leg == 1u)
                {
                    goal[k] = start[k];
                }
                else
                {
                    goal[k] = ((k % 2u) == 0u) ? (start[k] + MOVE_DELTA) : (start[k] - MOVE_DELTA);
                }
            }
            r = dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, ids, goal, n_ids);
            PRINTF("  cycle %u leg %u: ONE sync write packet -> %s\r\n", cycle + 1u, leg + 1u, dxl_result_str(r));
            for (uint32_t t = 0; t < 20u; t++) /* 2 s, print every 100 ms */
            {
                PRINTF("    t=%u ms", t * 100u);
                for (uint8_t k = 0; k < n_ids; k++)
                {
                    uint32_t v = 0;
                    if (dxl_read_u32(ids[k], DXL_ADDR_PRESENT_POSITION, &v) == DXL_OK)
                    {
                        PRINTF("  ID%u=%u", (uint32_t)ids[k], v);
                    }
                    else
                    {
                        PRINTF("  ID%u=TIMEOUT", (uint32_t)ids[k]);
                        dxl_clear_bus_fault();
                    }
                }
                PRINTF("\r\n");
                SDK_DelayAtLeastUs(100000u, SystemCoreClock);
            }
        }
    }

    /* 5) Torque off for all: joints go free again. */
    for (uint8_t k = 0; k < n_ids; k++)
    {
        r = dxl_write(ids[k], DXL_ADDR_TORQUE_ENABLE, &off, 1u);
        PRINTF("  ID %u TORQUE OFF -> %s\r\n", (uint32_t)ids[k], dxl_result_str(r));
    }
    PRINTF("Sync Write move test done.\r\n");
    while (1)
    {
    }
#elif TEST_MODE == 6
    /* TEACH AND REPLAY (11/22). Torque OFF so you can pose the arm by hand.
     * 1) Leave the arm at REST: positions captured after a countdown.
     * 2) Move the arm to the TARGET pose and HOLD it: captured after a countdown.
     * 3) Torque turns ON right where you are holding it (goal = present, no jump).
     * 4) Slowly: REST -> TARGET -> REST, one sync write packet per move.
     * Torque stays ON at the end so the arm doesn't drop. Unplug 12 V
     * (while supporting the arm) to release it. */
    uint32_t rest[N_IDS], target[N_IDS], now[N_IDS], vel[N_IDS];
    uint8_t on = 1u, off = 0u;
    dxl_result_t r = DXL_OK;

    PRINTF("Teach and replay, %u servos. Keep a hand near the 12 V plug.\r\n", (uint32_t)N_IDS);
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        r = dxl_write(s_ids[k], DXL_ADDR_TORQUE_ENABLE, &off, 1u);
        PRINTF("  ID %u torque OFF -> %s\r\n", (uint32_t)s_ids[k], dxl_result_str(r));
        vel[k] = TEACH_VELOCITY;
    }
    if (!capture_pose("Leave the arm at REST (or put it there).", 5u, rest) ||
        !capture_pose("Now move the arm to the TARGET pose and HOLD it still.", 10u, target))
    {
        while (1)
        {
        }
    }

    PRINTF("\r\n>>> KEEP HOLDING. Torque turns ON at this pose in 3 s.\r\n");
    SDK_DelayAtLeastUs(3000000u, SystemCoreClock);
    (void)read_all(now);
    r = dxl_sync_write_u32(DXL_ADDR_PROFILE_VELOCITY, s_ids, vel, N_IDS);
    PRINTF("  profile velocity %u -> %s\r\n", TEACH_VELOCITY, dxl_result_str(r));
    r = dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, s_ids, now, N_IDS);
    PRINTF("  goal = where you hold it -> %s\r\n", dxl_result_str(r));
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        r = dxl_write(s_ids[k], DXL_ADDR_TORQUE_ENABLE, &on, 1u);
        PRINTF("  ID %u TORQUE ON -> %s\r\n", (uint32_t)s_ids[k], dxl_result_str(r));
    }
    PRINTF(">>> You can let go now. Replay starts in 3 s.\r\n");
    SDK_DelayAtLeastUs(3000000u, SystemCoreClock);

    go_to("REST", rest);
    SDK_DelayAtLeastUs(2000000u, SystemCoreClock);
    go_to("TARGET", target);
    SDK_DelayAtLeastUs(2000000u, SystemCoreClock);
    go_to("REST", rest);

    PRINTF("\r\nReplay done. Torque is still ON, holding REST.\r\n");
    PRINTF("To release: support the arm, then unplug the 12 V supply.\r\n");
    while (1)
    {
    }
#elif TEST_MODE == 7
    /* SAFE STOP DEMO (12/01). See the TEST_MODE 7 helpers above. */
    PRINTF("Safe Stop demo, %u servos, resume after %u s clear. Keep a hand near the 12 V plug.\r\n",
           (uint32_t)N_IDS, RESUME_CLEAR_MS / 1000u);
#if USE_CAN_STOP
    PRINTF("CAN Safe Stop ON: the brain FRDM (TEST_MODE 9) must be running, or the arm stays frozen.\r\n");
    can_d1_init(CAN_D1_ID_BRAIN_FLAG);
#else
    PRINTF("CAN Safe Stop OFF (USE_CAN_STOP 0): one-board demo.\r\n");
#endif
    sensors_init();
    for (uint8_t k = 0; k < N_IDS; k++)
    {
        dxl_result_t r = dxl_ping(s_ids[k], NULL, NULL);
        PRINTF("  ping ID %u -> %s\r\n", (uint32_t)s_ids[k], dxl_result_str(r));
    }
    dxl_clear_bus_fault();

#if USE_SAVED_POSES
    {
        static const uint32_t saved[SAVED_POSE_COUNT][sizeof(s_ids)] = SAVED_POSES;
        s_nPoses = SAVED_POSE_COUNT;
        (void)memcpy(s_poses, saved, sizeof(saved));
        PRINTF(">>> Using %u SAVED poses. Torque turns ON where the arm is now in 3 s.\r\n", s_nPoses);
        SDK_DelayAtLeastUs(3000000u, SystemCoreClock);
    }
#else
    teach_poses();
    PRINTF("\r\n>>> KEEP HOLDING the arm. Torque turns ON at this pose in 3 s.\r\n");
    SDK_DelayAtLeastUs(3000000u, SystemCoreClock);
#endif
    torque_on_here();
    PRINTF(">>> You can let go. Demo starts in 3 s. Wave a hand near a sensor to test the FREEZE.\r\n");
    safe_pause(3000u);

    for (uint32_t cycle = 1u;; cycle++)
    {
        char name[16];
        PRINTF("\r\n======== Demo cycle %u (freezes so far: %u) ========\r\n", cycle, s_freezes);
        for (uint8_t i = 0; i < s_nPoses; i++) /* out: REST -> ... -> last pose */
        {
            (void)snprintf(name, sizeof(name), "pose %u", i + 1u);
            safe_move(name, s_poses[i]);
            safe_pause(POSE_PAUSE_MS);
        }
        safe_pause(HOLD_AT_END_MS); /* show it holding the ring */
        for (int8_t i = (int8_t)s_nPoses - 2; i >= 0; i--) /* back the same way */
        {
            (void)snprintf(name, sizeof(name), "pose %d", i + 1);
            safe_move(name, s_poses[i]);
            safe_pause(POSE_PAUSE_MS);
        }
        safe_pause(REST_PAUSE_MS);
    }
#elif TEST_MODE == 8
    /* SENSORS ONLY (12/01): no servo moves. Use this first, right after wiring,
     * to see every sensor's number change when you put your hand in front of it. */
    PRINTF("Sensor check: no servo will move. One line every %u ms.\r\n", STATUS_PRINT_MS);
    PRINTF("  ToF-F/L/R in mm ('!' = would FREEZE), US-L/R in cm ('!' = FREEZE, '~' = HOLD), far = nothing seen\r\n");
#if USE_CAN_STOP
    /* 12/02: NO-ARM CAN CHECK. With USE_CAN_STOP 1 the motor board also shows
     * what the brain board sends over CAN (its ToF numbers and STOP flag) and
     * answers with its own frame, so the link can be shown without the arm. */
    PRINTF("CAN check ON: shows the brain board's ToF flag frames (no servos move).\r\n");
    can_d1_init(CAN_D1_ID_BRAIN_FLAG);
#endif
    sensors_init();
    uint32_t last = 0u;
#if USE_CAN_STOP
    bool cSeen = false;
    uint8_t cFlags = 0u, cLastFlags = 0u, cSeq = 0u;
    uint16_t cMm[3] = {0u, 0u, 0u};
    uint32_t cLastRx = 0u, cRx = 0u, cLastTx = 0u;
#endif
    while (1)
    {
        sensors_poll();
#if USE_CAN_STOP
        uint8_t d[8];
        while (can_d1_receive8(d))
        {
            cSeen   = true;
            cLastRx = millis();
            cFlags  = d[0];
            cMm[0]  = (uint16_t)(((uint16_t)d[2] << 8) | d[3]);
            cMm[1]  = (uint16_t)(((uint16_t)d[4] << 8) | d[5]);
            cMm[2]  = (uint16_t)(((uint16_t)d[6] << 8) | d[7]);
            cRx++;
            if (cFlags != cLastFlags)
            {
                PRINTF(">>> t=%u CAN flag from brain: %s (ToF L=%u R=%u mm)\r\n", millis(),
                       ((cFlags & CAN_D1_FLAG_FREEZE) != 0u) ? "FREEZE" : "CLEAR", (uint32_t)cMm[0], (uint32_t)cMm[1]);
                cLastFlags = cFlags;
            }
        }
        if ((millis() - cLastTx) >= CAN_D1_PERIOD_MS)
        {
            uint8_t m[8] = {0u, cSeq, 0u, 0u, 0u, 0u, 0u, 0u}; /* "running, not frozen" */
            if (can_d1_send8(CAN_D1_ID_MOTOR_STATE, m))
            {
                cSeq++;
            }
            cLastTx = millis();
        }
#endif
        if ((millis() - last) >= STATUS_PRINT_MS)
        {
            last = millis();
            sensors_print_line();
#if USE_CAN_STOP
            {
                uint8_t tec, rec, cst;
                can_d1_errors(&tec, &rec, &cst);
                PRINTF("C link=%s flag=%s ToF-L=%u ToF-R=%u ToF-F=%u rx=%u TEC=%u REC=%u state=%u\r\n",
                       !cSeen ? "NONE" : (((millis() - cLastRx) > CAN_D1_TIMEOUT_MS) ? "LOST" : "ok"),
                       ((cFlags & CAN_D1_FLAG_FREEZE) != 0u) ? "FREEZE" : "clear", (uint32_t)cMm[0],
                       (uint32_t)cMm[1], (uint32_t)cMm[2], cRx, (uint32_t)tec, (uint32_t)rec, (uint32_t)cst);
            }
#endif
        }
    }
#elif TEST_MODE == 9
    /* BRAIN BOARD (12/02): 3 ToF -> Safe Stop flag over CAN-FD. No servos.
     * The ToF cable plugs into J8 exactly as on the motor board (sensors_d1.h). */
    PRINTF("BRAIN board: ToF Safe Stop flag over CAN-FD, ID 0x%03x every %u ms.\r\n", CAN_D1_ID_BRAIN_FLAG,
           CAN_D1_PERIOD_MS);
    can_d1_init(CAN_D1_ID_MOTOR_STATE);
    sensors_init();
    sensors_use_ultrasonics(false); /* the ultrasonics stay on the motor board */
    {
        static const uint8_t order[3] = {1u, 2u, 0u}; /* side-left, side-right, forward */
        uint8_t seq = 0u, lastFlags = 0xFFu, motorState = 0u, motorFreezes = 0u;
        uint32_t lastTx = 0u, lastPrint = 0u, lastMotorRx = 0u, sent = 0u, notAcked = 0u, motorRx = 0u;
        bool motorSeen = false;
        while (1)
        {
            sensors_poll();
            const safe_status_t *st = sensors_status();
            uint8_t flags           = (st->level == SAFE_FREEZE) ? CAN_D1_FLAG_FREEZE : 0u;

            /* Send every 100 ms, and right away when the flag changes. */
            if ((flags != lastFlags) || ((millis() - lastTx) >= CAN_D1_PERIOD_MS))
            {
                uint16_t mm[3];
                for (uint8_t k = 0; k < 3u; k++)
                {
                    uint8_t i = order[k];
                    mm[k]     = st->tof_valid[i] ? st->tof_mm[i] : (uint16_t)CAN_D1_NO_READING;
                }
                uint8_t d[8] = {flags,
                                seq,
                                (uint8_t)(mm[0] >> 8),
                                (uint8_t)mm[0],
                                (uint8_t)(mm[1] >> 8),
                                (uint8_t)mm[1],
                                (uint8_t)(mm[2] >> 8),
                                (uint8_t)mm[2]};
                if (can_d1_send8(CAN_D1_ID_BRAIN_FLAG, d))
                {
                    if (flags != lastFlags)
                    {
                        if (flags != 0u)
                        {
                            PRINTF(">>> t=%u sent flag FREEZE (%s)\r\n", millis(), st->reason);
                        }
                        else
                        {
                            PRINTF(">>> t=%u sent flag CLEAR\r\n", millis());
                        }
                    }
                    lastFlags = flags;
                    seq++;
                    sent++;
                    lastTx = millis();
                }
                else if ((millis() - lastTx) >= CAN_D1_PERIOD_MS)
                {
                    notAcked++; /* nobody ACKed the last frame: motor board off, or cable? */
                    lastTx = millis();
                }
                else
                {
                    /* flag changed but the last frame is still going out: try next loop */
                }
            }

            uint8_t r[8];
            while (can_d1_receive8(r))
            {
                motorSeen    = true;
                lastMotorRx  = millis();
                motorState   = r[0];
                motorFreezes = r[2];
                motorRx++;
            }

            if ((millis() - lastPrint) >= 500u)
            {
                uint8_t tec, rec, cst;
                const char *motor;
                lastPrint = millis();
                can_d1_errors(&tec, &rec, &cst);
                if (!motorSeen)
                {
                    motor = "NONE";
                }
                else if ((millis() - lastMotorRx) > CAN_D1_TIMEOUT_MS)
                {
                    motor = "LOST";
                }
                else
                {
                    motor = (motorState != 0u) ? "FROZEN" : "running";
                }
                sensors_print_line();
                PRINTF("C sent=%u not-acked=%u motor=%s freezes=%u rx=%u TEC=%u REC=%u state=%u\r\n", sent,
                       notAcked, motor, (uint32_t)motorFreezes, motorRx, (uint32_t)tec, (uint32_t)rec,
                       (uint32_t)cst);
            }
        }
    }
#else
    part_a();
    part_b();
    PRINTF("\r\n==== RESULT: %u passed, %u failed ====\r\n", s_pass, s_fail);

    /* Then a status line 10 times a second, like the control loop will. */
    uint32_t pos = 0, n = 0;
    while (1)
    {
        fake_servo_set_present_position(pos);
        pos = (pos + 7u) % 4096u; /* pretend the joint is moving */
        uint32_t v     = 0;
        dxl_result_t r = dxl_read_u32(SERVO_ID, DXL_ADDR_PRESENT_POSITION, &v);
        const dxl_stats_t *st = dxl_get_stats();
        if ((n++ % 10u) == 0u)
        {
            PRINTF("S,%u,%s,pos=%u,rtt=%u,fails=%u,fault=%u\r\n", n, dxl_result_str(r), v, st->last_rtt_us,
                   st->consecutive_fails, st->bus_fault);
        }
        SDK_DelayAtLeastUs(10000u, SystemCoreClock); /* 100 Hz loop, print every 10th = 10 Hz */
    }
#endif
}
