# Safe Stop on one board: wiring + test guide (12/01)

**What this is:** your working teach-and-replay program (TEST_MODE 6, 11/22) with Safe Stop added. It all runs on **one FRDM**, the motor board with the servo perfboard. It uses no CAN and no second board.

- **TEST_MODE 8 = sensors only.** No servo moves. It prints every sensor 5 times a second. Run this first.
- **TEST_MODE 7 = Safe Stop demo.** You teach up to 8 poses with the keyboard, and then it loops them forever:
  - **FREEZE:** side ToF < 8 cm, ultrasonic < 45 cm, a side ToF stops answering, or the servo bus fails 3 reads in a row. Every joint holds where it is right now. Torque stays on, so nothing drops.
  - **HOLD:** ultrasonic 45-100 cm. The current move finishes, but the next one waits.
  - **RESUME:** happens on its own after 3 s of all-clear (the 11/06 decision).
- TEST_MODE 6 is unchanged. Set `TEST_MODE 6` to get the old program back.

Compiled here with ARM GCC 13.2 against **your laptop's SDK headers** using `-Wall -Wextra -Werror` (modes 6, 7, 8 and the saved-poses option). That's the same strictness as the SDK build. **It has not run on hardware yet.**

---

## 1. Wiring (USB and 12 V unplugged, GND first)

> **CHANGED from the 11/30 wiring doc:** the ultrasonic ECHO wires move to **J1-10 and J1-8**. The ToF cable now plugs into the **motor board's J8**, using the same pin numbers as the brain-board plan, so later on that plug can simply move to the brain board for D2.
> Why: on one board, P4_0/P4_1 (J8-4/J8-3, the same pins as J2-18/J2-20) are the ToF I2C bus, so the ultrasonic ECHO can't share them.

| Sensor | Wire | Motor FRDM pin | MCU pin | Source |
|---|---|---|---|---|
| All 3 ToF | 3V3 / GND | J8-1 / J8-2 | power | brain pin map v2 |
| All 3 ToF | SCL | **J8-3** | P4_1 | UM12018 Table 21 |
| All 3 ToF | SDA | **J8-4** | P4_0 | UM12018 Table 21 |
| ToF forward (below camera) | XSHUT | J8-8 | P0_7 | Table 21 |
| ToF side-left (on ID2) | XSHUT | J8-5 | P4_6 | Table 21 |
| ToF side-right (on ID2) | XSHUT | J8-7 | P4_7 | Table 21 |
| Ultrasonic LEFT | TRIG | **J2-2** | P0_28 | UM12018 Table 18 (ARD_D8) |
| Ultrasonic LEFT | ECHO | **J1-10** | P0_30 | Table 17 (ARD_D4, SJ2 default) |
| Ultrasonic RIGHT | TRIG | **J1-16** | P0_31 | Table 17 (ARD_D7) |
| Ultrasonic RIGHT | ECHO | **J1-8** | P1_23 | Table 17 (ARD_D3, SJ1 default) |
| Both ultrasonics | VCC / GND | J3-4 (3V3) / J3-14 (GND) | power | wiring doc 11/30 |

- **Don't touch these pins:** J1-2, J1-4 and J1-6 (servo perfboard), and J3-8, J3-10 and J3-12 (perfboard P1).
- **RCWL-1601 on 3.3 V:** connect ECHO straight to the pin, with no divider. An HC-SR04 at 5 V would need the 1k/2k divider.
- **"Left" and "right"** are just names. If the printout shows your hand on the wrong side, swap the names in your notes, not the wires.

## 2. Put the files in the project (already done for you)

The files are in `C:\SDK\frdm_mcxn947\FreestandingCode\frdmmcxn947_lpflexcomm_interrupt_transfer_cm33_core0\`:
- **New:** `sensors_d1.c`, `sensors_d1.h`, `vl53l0x.c`, `vl53l0x.h` (the same driver as the ToF cone test)
- **Changed:** `dxl_step1_main.c` (adds modes 7 and 8) and `CMakeLists.txt` (adds the 2 new .c files)
- **Backups of your 11/22 versions:** `dxl_step1_main_backup_1201.c` and `CMakeLists_backup_1201.txt`

Because `CMakeLists.txt` changed, do a **clean/pristine build** once (in MCUXpresso for VS Code: right-click the project → Pristine Build). If the first build shows an error, send me the **first** error line.

## 3. Test order (each step proves one thing before the next)

### Step A: sensors only, arm unpowered (15 min)
1. In `dxl_step1_main.c`, set `#define TEST_MODE  8`. Build, flash, and open COM4 at 115200.
2. At start-up you should see:
   ```
   [TOF] forward   : ok, address 0x30
   [TOF] side-left : ok, address 0x31
   [TOF] side-right: ok, address 0x32
   ```
   If one says `NO answer`, check its XSHUT wire first, then 3V3 and SDA/SCL.
   **Physical picture:** all three sensors wake up with the same name (0x29). The board switches them on one at a time through XSHUT and renames each one, so a bad XSHUT wire shows up as exactly that sensor missing.
3. Then you'll see lines like:
   ```
   S t=5200 CLEAR  ToF-F=143mm ToF-L=far ToF-R=far US-L=far US-R=far
   ```
   Put your hand ~5 cm in front of each side ToF: it should read `ToF-L=50mm!` and the line should say `FREEZE`. Walk toward each ultrasonic: at 45-100 cm you should see `~` and `HOLD`, and closer than 45 cm you should see `!` and `FREEZE`.
4. **Pass:** each of the 5 sensors reacts to your hand, and with no hand around the line stays `CLEAR` for 30 s.
   - If a sensor reads `BUSY` all the time, its ECHO is stuck high: check that wire.
   - If an ultrasonic reads `far` all the time, check TRIG, VCC and GND.

### Step B: arm powered, teach once (15 min)
1. Set `#define TEST_MODE  7`. Build and flash. Then turn on 12 V (same order as always).
2. Support the arm, pose it, and press keys in the terminal: `s` saves a pose, `p` prints where the arm is, and `d` means done.
   For holding a ring: **1 REST, 2 above the ring (gripper open), 3 at the ring (open), 4 gripper closed on the ring, 5 lifted.** The demo runs 1→5, holds for 4 s, then comes back 5→1 (that sets the ring back down and opens the gripper).
3. When you press `d`, it prints two lines that start with `#define SAVED_POSE_COUNT` and `#define SAVED_POSES`. **Copy them into your notes.**
4. Keep holding the arm. Torque turns on at your pose 3 s later, and then the loop starts.

### Step C: the freeze test (20 min)
1. While it moves, put your hand next to a side ToF. You should see:
   ```
   >>> FREEZE #1 at t=...: ToF side-left 62 mm (hold-here packet OK, 7 ms after detection)
   ```
   The arm stops. Take your hand away: `all clear, resuming in 3 s`, then `RESUME`, and it carries on to the same pose.
2. Do the same thing by walking in close to an ultrasonic (< 45 cm).
3. Bus test: unplug the servo data pigtail for 2 s while the arm moves. You should get `FREEZE ... servo bus fault`. Plug it back in, and it should resume after 3 s.
4. **Pass:** 10 freezes in a row, every one stops the arm and every one resumes. No freezes happen with nobody near it for 5 full cycles.

### Step D: make it demo-proof (10 min)
- Paste the two saved lines over the `SAVED_POSE_COUNT` / `SAVED_POSES` lines near the top of `dxl_step1_main.c`, set `#define USE_SAVED_POSES  1`, and rebuild. From now on, power-up goes straight into the demo loop with no re-teaching.
- Save a copy of that file as `dxl_step1_main_SDD_FINAL.c`.

## 4. If something false-trips (settings in `sensors_d1.h`)

| Problem | Fix |
|---|---|
| A side ToF trips on the puzzle, the table or the ring | Lower `TOF_SIDE_TRIP_MM` (80 → 50), or set `TOF_USE_SIDE_LEFT`/`RIGHT` to 0 |
| Visitors 45-100 cm away keep it on HOLD | Set `US_HOLD_ENABLE 0` (freeze zone stays), or tape a crowd line |
| An ultrasonic sees the table or the arm itself | Re-aim it, or set `US_USE_LEFT`/`RIGHT` to 0 |
| Arm stops short at the "closed on ring" pose | Normal: it prints `settled` and carries on |
| Moves too slow or too fast | `DEMO_VELOCITY` in `dxl_step1_main.c` (20 = ~4.6 rpm). Slower = shorter stopping distance |

## 5. What to say Thursday (honest numbers)

- "Detection to stop command" is printed on every freeze (`... ms after detection`). It covers our side only. The servo still needs a moment to brake.
- The sensor side adds roughly 70 ms for a side ToF (two 33 ms readings) and roughly 140 ms for an ultrasonic (two pings, 70 ms apart). These are design numbers from the settings, **not measured**. To claim a measured number, film a freeze in slow motion or put a scope on TRIG and the servo DATA line.
- **D2 plan:** move the ToF plug to the brain board and send STOP over CAN-FD. The pin numbers are already the same.
