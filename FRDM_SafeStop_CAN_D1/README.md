# FRDM Safe Stop + CAN-FD (D1, Senior Design Day 12/03/2026)

Interference detection ("Safe Stop") and the board-to-board CAN-FD link for the NXP robot arm. It runs on two FRDM-MCXN947 boards.

- **Brain board** reads 3 VL53L0X ToF sensors and sends a FREEZE / CLEAR flag over CAN-FD.
- **Motor board** drives the Dynamixel arm (teach-and-replay) and freezes it when any of these happens:
  - the brain's flag says FREEZE
  - the CAN link goes quiet for 300 ms
  - an ultrasonic sensor sees a hand
  - the servo bus fails
- The motor board resumes on its own after 3 s of all clear.

It is one MCUXpresso project, and `TEST_MODE` picks the role, so both boards are built from the same code.

> **Status:** these all worked on the real arm on 12/02/2026:
> - the CAN link
> - the ToF freeze over CAN
> - the link-loss freeze
> - the ultrasonic freeze
> - auto-resume
>
> The ToF auto-recovery (`tof_recover()` in `sensors_d1.c`) compiles clean but has **not yet run on hardware**.

---

## 1. Which mode does what (`#define TEST_MODE` in `dxl_step1_main.c`)

| Mode | Board | What it does |
|---|---|---|
| **7** | Motor | Safe Stop demo. Teach up to 8 poses with the keyboard (`s` save, `p` play, `d` delete), then loop them. Freezes on ultrasonic / servo-bus fault, plus the CAN flag and link loss when `USE_CAN_STOP 1`. |
| **8** | either | Sensors only: no servo moves, sensor status 5 times a second. With `USE_CAN_STOP 1` it also shows the brain's CAN frames (a no-arm CAN check). |
| **9** | Brain | Reads the 3 ToF and sends flag frame 0x020 every 100 ms, and at once on a change. No servos. |
| 0-6 | Motor | Earlier servo-driver bring-up tests (self-test, TX_EN, flood, read, move, sync write, teach-and-replay). |

Other switches:
- `USE_CAN_STOP` (main.c): 1 = motor board also obeys CAN. 0 = one-board demo, no CAN.
- `USE_SAVED_POSES` (main.c)
- Sensor thresholds: `sensors_d1.h`

## 2. Wiring

**CAN (J10 to J10):** pin 1 CAN_H, pin 2 CAN_L, pin 4 GND. Never use pin 3 (5 V).
- Termination (124 Ω) is already on each board, so two boards read about 62 Ω between H and L.
- Source: FRDM schematic spf-90818_c sheet 08; UM12018 Table 14.

**3 ToF on brain J8** (VL53L0X / GY-VL53L0XV2, I2C on LPI2C2, 100 kHz):

| J8 | Signal | | J8 | Signal |
|---|---|---|---|---|
| 1 | 3V3 (all) | | 5 | XSHUT side-left |
| 2 | GND (all) | | 6 | empty |
| 3 | SCL P4_1 (all) | | 7 | XSHUT side-right |
| 4 | SDA P4_0 (all) | | 8 | XSHUT forward |

- At start-up the sensors are woken one at a time with XSHUT and moved to addresses 0x30 (forward), 0x31 (left) and 0x32 (right).

**2 ultrasonic sensors on the motor board** (RCWL-1601 at 3.3 V):
- Left: TRIG J2-2 (P0_28), ECHO J1-10 (P0_30)
- Right: TRIG J1-16 (P0_31), ECHO J1-8 (P1_23)
- Power: J3-4 / J3-14

## 3. CAN frames (`can_d1.h`)

Bus: 500 kbit/s, CAN-FD frames, bit-rate switch off, 8 bytes, 11-bit IDs.
- CAN clock = PLL0 150 MHz ÷ 3 = 50 MHz.
- Pins: P1_10 TXD / P1_11 RXD, ALT11.

| ID | Direction | Rate | Bytes |
|---|---|---|---|
| 0x020 | brain → motor | 100 ms, and at once when the flag changes | 0 flags (bit 0 = FREEZE), 1 counter, 2-3 left mm, 4-5 right mm, 6-7 forward mm (big-endian, 65535 = none) |
| 0x021 | motor → brain | 100 ms | 0 frozen, 1 counter, 2 freeze count |

The motor board treats "no 0x020 frame for 300 ms" as FREEZE. This is the fail-safe.

## 4. Safe Stop rules (`sensors_d1.h`)

| Sensor | FREEZE when | Clears when |
|---|---|---|
| Side ToF (left, right) | 2 readings in a row < 80 mm | 2 readings in a row > 100 mm (hysteresis) |
| Side ToF silent > 500 ms | always (fail-safe). After that it is re-addressed automatically, at most once per second | it answers again and reads clear |
| Forward ToF | never: used for ring distance only | |
| Ultrasonic | 2 readings in a row < 25 cm | |
| Servo bus | 3 failed reads | |
| CAN (motor board) | brain flag FREEZE, or no frame for 300 ms | |

Resume: automatic after 3 s of all clear.

## 5. Results so far (12/01-12/02/2026)

- **CAN link:** 1083 frames sent = 1083 received, 0 unacknowledged, TEC/REC = 0.
- **On the arm:**
  - Hand at a brain-board ToF → motor board froze the arm → resumed after 3 s.
  - Pulling CAN_H or resetting the brain → link-loss freeze → resumed after reconnect.
- **ToF through the final harness** (logs in `docs/test_logs/`):
  - left froze at 75 mm, clearing above 100 mm
  - right froze at 62-72 mm
  - forward tracked 66-80 mm with no freeze (correct)
  - no dropouts in 40 s
- **Found by testing:** a loose SCL crimp dropped all 3 ToF at once. A power or bus blip resets the VL53L0X to address 0x29. That is why auto-recovery was added.
- **ToF cone (bench, 11/13):** about ±15° at 15-25 cm, ±11° at 50 cm, ±8° at 60 cm. Zero false detections.
- **Ultrasonic:** reliable under about 30 cm. The RCWL-1601 reads phantom echoes past about 30 cm (same at 5 V and on a second unit), so it freezes only under 25 cm.
- **Not measured yet (D2):** hand-to-freeze latency. The design estimate is < 20 ms added by CAN.

## 6. Build and flash (MCUXpresso for VS Code, SDK 26.06)

1. Import this folder as an existing project. The extension recreates `mcux_include.json`, `.vscode/` and `svd/`, which are not in git because they hold PC-specific paths.
2. Set `TEST_MODE` (and `USE_CAN_STOP`), then do a **Pristine Build** the first time.
3. Flash one board at a time: only that board's USB plugged in. Serial runs at 115200; each board gets its own COM port.
4. Order for two boards:
   - brain = `TEST_MODE 9`
   - motor = `TEST_MODE 7` + `USE_CAN_STOP 1`

Step-by-step guides with expected terminal output: `docs/CAN_TOF_FLAG_TWO_BOARD_GUIDE.md` and `docs/SAFE_STOP_ONE_BOARD_GUIDE.md`.

## 7. Files

| File | What |
|---|---|
| `dxl_step1_main.c` | all test modes, Safe Stop demo (7), brain board (9) |
| `sensors_d1.c/.h` | ToF + ultrasonic reading, FREEZE / HOLD / CLEAR decision, ToF auto-recovery |
| `vl53l0x.c/.h` | VL53L0X driver (port of Pololu's, see THIRD_PARTY_NOTICES.md) |
| `can_d1.c/.h` | tiny FlexCAN CAN-FD link: init, send8, receive8, error counters |
| `dxl*.c/.h`, `fake_servo.*` | Dynamixel Protocol 2.0 driver on LPUART single-wire + bench fake servo |
| `frdmmcxn947_cm33_core0/` | board files from the SDK example (pins, clocks); `prj.conf` adds the FlexCAN driver |
