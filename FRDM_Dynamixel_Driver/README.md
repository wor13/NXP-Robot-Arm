# FRDM-MCXN947 Dynamixel servo driver (Step 1)

Author: Isaac (Communication / Data Processing)

Driver that lets the FRDM-MCXN947 talk to the arm's Dynamixel servos
(Protocol 2.0, half-duplex UART at 1 Mbps), plus a test program that checks
the driver against a "fake servo" running on a second UART of the same board.

Status (10/24): all 20 tests in Parts A and B passed on the FRDM board.
The original fake-servo test passed; the optional D1 build has also been tested on the real arm. See [SDD_SERIAL_DEMO.md](SDD_SERIAL_DEMO.md) for the current movement procedure and its limits.

## Files

| File | What it does |
|---|---|
| `dxl.h` / `dxl.c` | Driver you call from your code: ping, read, write, sync write. Latches a bus fault after 3 failed reads. |
| `dxl_protocol.h` / `.c` | Builds and checks Protocol 2.0 packets (header, CRC, byte stuffing). No hardware here. |
| `dxl_port.h` / `.c` | Hardware layer: LPUART2 on FlexComm 2 (TX J1-4, RX J1-2), TX_EN on J1-6 (P0_29), 1 Mbps. |
| `fake_servo.h` / `.c` | Pretend servo on LPUART1 (RX J2-6, TX J2-10), used only for testing. |
| `dxl_step1_main.c` | Test program. Results print on the MCU-Link COM port at 115200. |
| `frdmmcxn947_cm33_core0/` | Board files (pins, clocks) from the SDK example. |

## How to build

1. Install the MCUXpresso SDK for FRDM-MCXN947 and MCUXpresso for VS Code.
2. Import the SDK example `driver_examples/lpflexcomm/interrupt_transfer`
   as a freestanding project. This project started from that example.
3. Copy these files into that project folder, replacing the ones with the same name.
4. Build and flash as usual. Open the COM port at 115200 to see the results.

Pick what the test program does with `TEST_MODE` at the top of `dxl_step1_main.c`.

## Real arm bring-up

Use the team's shield with LPUART2 and TX_EN. Remove the fake-servo loopback
jumpers before connecting the shield. Use the same MCUXpresso project and
SDK setup as above. From the project directory after MCUXpresso generates
`mcux_include.json`, configure and build the read-only application.

```powershell
cmake --preset debug -DPLEXUS_ARM_APP=ON -DPLEXUS_ARM_JOG=OFF
cmake --build --preset debug
```

Open the MCU-Link debug console at 115200 after flashing. It reports
IDs 11, 12, 13, 1, 2 and 3 with their models, modes, goal and present
positions, torque state, hardware error, watchdog and motion profiles.
Press `r` to refresh. Watchdog value 255 represents an expired watchdog.

Once the shield reliably reads all six motors, build the optional jog
with `-DPLEXUS_ARM_JOG=ON` and reflash. With the gripper empty, the base
swing clear, and the arm already holding, press `r`, then `+` or `-`
and `y` to send one 11-count jog to ID 11. The jog checks the installed
motor models and modes, position limits, and feedback. It requires the
base to have a velocity profile of 1–18 and acceleration profile of 1–5.
The application preserves the other joints' goals and leaves torque as
set by the operator. After a jog failure, the console stays available for
diagnostics and blocks subsequent jogs until reset.

This is the board bring-up application. The taught pick-and-place route
requires a physically qualified waypoint export before firmware replay.

## D1 tabletop pickup

**Current firmware procedure:** [SDD_SERIAL_DEMO.md](SDD_SERIAL_DEMO.md). The commands and pose records below document earlier bring-up and may describe older motor settings or routes. Build with `PLEXUS_ARM_APP=ON` and `PLEXUS_ARM_D1=ON`; the current cold-start position P gains are `1600, 1800, 1600, 2200, 1000, 1000` for IDs `11, 12, 13, 1, 2, 3`, with Goal PWM ceiling `885`. On FRDM RESET, a healthy empty arm now attempts a guarded return to saved rest from its measured pose. The tabletop demo uses `Y` ring alignment, one loaded `N` trial, and `B` board-support confirmation before `A` repeat; `E` and `F` select the higher, uncalibrated endpoint for the current session. Send `x` to stop. Keep the arm supported during reset or power changes.

The supervised D1 console uses the FRDM and shield for every motor command.
The laptop runs a serial terminal at 115200 baud. Use the shield setup in
[SETUP.md](SETUP.md). Build from the configured MCUXpresso project folder.

```powershell
cmake --preset debug -DPLEXUS_ARM_APP=ON -DPLEXUS_ARM_JOG=OFF -DPLEXUS_ARM_D1=ON
cmake --build --preset debug
```

Commands use Enter. The `h` confirmation accepts a single `y` character.

| Command | Use |
| --- | --- |
| `r` | Read six motors, including jaw current and temperature. |
| `h` then `y` | With the arm and wrist supported and clear, establish holding torque at the present encoders. Sets slow motion profiles. All motors use Mode 3. |
| `j 12 -20` | Jog shoulder ID 12 by −20 counts (about −1.8°). Available for IDs 11, 12, 13, 1 and 2. Start with small steps near the table. |
| `o` / `c` | Open ID 3 to about 106.5° / close to the tested 80° target. Confirm the ring is seated before opening. |
| `c800` | Close ID 3 in small steps and report the measured encoder count, commanded goal, and current at the first sample of 800 mA or higher in magnitude. Stops tightening at the tested 80° target if the threshold is not reached. |
| `C` | At the tabletop pickup pose, close ID 3 in four-count steps and stop when sustained current and encoder lag detect contact. A 450 mA current ceiling unloads the jaw if contact is not confirmed first. Check both pads visually. |
| `ct` | Close to the same tested 80° target and report the peak sampled current and the current at the end of an 800 ms arrival check. Use with the ring supported on the tabletop. |
| `x` | Cancel an active arm move or arrival wait. The last transmitted holding goals remain active. |
| `t` / `k ID` | Supported, empty-jaw gain tests. `t` stages shoulder ID 12, and `k ID` stages one of the other motors. Each test leaves its verified gain and temporary Goal PWM cap active. |
| `w 700` | Set and verify the shoulder's Goal PWM cap at 700 with ID 12 torque off. |
| `b` | With all six motors stationary and torque off, set position P to 2240 on ID 12, 1600 on IDs 11 and 13, and 1000 on IDs 1–3. Set Goal PWM to 885 on all six. Readback is checked. This ceiling does not prevent overload. |
| `L` | Load the Nov 25 OpenRB tabletop pregrip into `s0` and the taught resting pose into `s3`. Historical `s1`–`s2` lift slots are inactive until retaught. Sends no motion. `U`/`D`/`v` remain disabled until the lift route is retaught. |

Arm moves keep checking feedback after sending the final joint goals. The console reports lagging joints every two seconds and finishes when the encoders satisfy the arrival check, the operator sends `x`, or a fault is detected.
| `s0` through `s3` | Capture the current settled arm pose in a RAM slot. |
| `g0` through `g3` | Move to a taught pose with synchronized arm goals and encoder checks. The jaw keeps its previous goal. |

1. With the ring removed, run `r` and then `h` with the arm supported.
   Verify all six show torque on. Open the jaws with `o`. Keep the arm
   close to the tabletop work area before teaching the pickup.
2. Mark the ring's position. Teach `s0` just above and short of the ring,
   `s1` at pickup height with both pads clear of the table, `s2` about 5 mm
   higher, and `s3` at a visible hold height (about 20 mm). Use slow jogs
   and measure the actual jaw motion. The firmware replays joint waypoints,
   so it can curve between them. Confirm the path in both directions.
3. Rehearse `g0 → g1 → g2 → g3 → g2 → g1 → g0` with the ring removed.
   Each adjacent move is limited to 180 counts per joint. If a move fails,
   inspect the obstruction or tracking error before retrying.
4. Place the ring on its mark. Run `g0 → g1 → c → g2`. Verify that the ring
   rises with the jaws. Run `g3` and hold five seconds. Then run
   `g2 → g1 → o → g0`, opening only when the ring is back on the table.
   Repeat and record slips or drops. Use `r` at the hold pose to log jaw
   current and temperature. The 800 mA observation is a comparison point.

RAM pose slots are cleared by a reset or reflash. The Nov 12 verified route
is recorded in `data/tested_tabletop_route_20261112.json`; the Nov 17 rest
pose and moderate motor settings are in `config/`. All four arm poses are
compiled into `arm_d1.c`. After flashing this version, `L` restores the slots
without moving the arm. See `data/RESTORE_TESTED_LIFT.md` before replaying it.
The operator verifies ring placement; there is no automatic slip detection.

For the guarded automatic startup, tabletop `T`/`U`/`D` commands, and latched
safe-stop behavior, see [DEMO_STARTUP_AND_TABLETOP.md](DEMO_STARTUP_AND_TABLETOP.md).

## Test wiring (USB unplugged while wiring)

- J1-4 (driver TX) -> J2-6 (fake servo RX)
- J2-10 (fake servo TX) -> J1-2 (driver RX)
