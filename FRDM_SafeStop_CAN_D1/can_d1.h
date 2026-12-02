/*
 * can_d1.h - tiny CAN-FD link for Senior Design Day (D1), 12/02.
 *
 * One small job: the BRAIN FRDM sends a "Safe Stop flag" frame every 100 ms,
 * and the MOTOR FRDM sends its own state back every 100 ms. Polling only (no
 * interrupts), same style as Reece's tested CAN code (CAN from Reece/
 * flexcan_interrupt_transfer.c, 11/11).
 *
 * BUS SETTINGS (both boards must match; spec 6.8 / integration can_msgs.h)
 *   500 kbit/s, CAN-FD frames (EDL = 1), bit-rate switch OFF (BRS = 0),
 *   8 data bytes, 11-bit IDs.
 *
 * PINS (stock FRDM, no rework): CAN0_TXD = P1_10, CAN0_RXD = P1_11, ALT11.
 *   Same mux as Reece's pin_mux.c ("PORT1_10 (pin C3) is configured as
 *   CAN0_TXD", "PORT1_11 (pin D3) is configured as CAN0_RXD"). These go to the
 *   on-board CAN transceiver; the bus itself is header J10 (CAN_H, CAN_L, GND).
 *
 * FRAMES
 *   0x020 BRAIN -> MOTOR "safety flag", every 100 ms + at once when it changes
 *     byte 0  flags: bit0 = FREEZE request (side ToF tripped or dead)
 *     byte 1  counter (0..255, +1 per frame) - lets you see frames are fresh
 *     byte 2-3 side-left ToF mm  (big end first; 0xFFFF = no reading)
 *     byte 4-5 side-right ToF mm
 *     byte 6-7 forward ToF mm    (ring distance, NOT a stop input)
 *   0x021 MOTOR -> BRAIN "motor state", every 100 ms
 *     byte 0  1 = frozen, 0 = moving/normal
 *     byte 1  counter
 *     byte 2  number of freezes so far (low 8 bits)
 *   IDs 0x020 / 0x021 are the heartbeat IDs of integration/common/can_msgs.h,
 *   and bit0 = HB_BRAIN_FLAG_FREEZE_REQ there, so D2 can grow from this.
 */
#ifndef CAN_D1_H
#define CAN_D1_H

#include <stdint.h>
#include <stdbool.h>

#define CAN_D1_BITRATE       500000u
#define CAN_D1_ID_BRAIN_FLAG 0x020u
#define CAN_D1_ID_MOTOR_STATE 0x021u
#define CAN_D1_FLAG_FREEZE   0x01u
#define CAN_D1_PERIOD_MS     100u   /* 11/06 decision: heartbeat 100 ms      */
#define CAN_D1_TIMEOUT_MS    300u   /* 11/06 decision: 300 ms = link lost    */
#define CAN_D1_NO_READING    0xFFFFu

/* Set up pins, the CAN clock (PLL0 150 MHz / 3 = 50 MHz) and CAN0.
 * rx_id = the one ID this board listens to. Prints the clock it got. */
void can_d1_init(uint32_t rx_id);

/* Send 8 bytes. Never waits: returns false if the previous frame has not
 * been acknowledged yet (e.g. nobody else on the bus). */
bool can_d1_send8(uint32_t id, const uint8_t data[8]);

/* true + 8 bytes if a new frame arrived since the last call. */
bool can_d1_receive8(uint8_t data[8]);

/* Error counters. state: 0 = OK (error active), 1 = error passive, 2/3 = bus off */
void can_d1_errors(uint8_t *tec, uint8_t *rec, uint8_t *state);

#endif
