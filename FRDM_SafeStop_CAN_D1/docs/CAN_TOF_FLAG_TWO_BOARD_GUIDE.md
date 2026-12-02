# ToF STOP flag over CAN-FD: two-board test guide (12/02)

**What this is:** the same project you already build, plus a small CAN file. It is compiled and checked, but it **has not run on hardware yet.**
- **Brain FRDM (Seth's board): `TEST_MODE 9`.** It reads the 3 ToF and sends a CAN-FD frame every 100 ms that says FREEZE or CLEAR. When the flag changes, it sends right away instead of waiting for the next 100 ms.
- **Motor FRDM (your board with the perfboard): `TEST_MODE 7` with `USE_CAN_STOP 1`.** It runs the same Safe Stop demo as last night. It also freezes when:
  - the brain's flag says FREEZE, or
  - no brain frame has arrived for 300 ms (link lost; this is the fail-safe from the 11/06 decision).
  
  It resumes on its own after 3 s of all clear, like before.
- **`USE_CAN_STOP 0` (the default on your laptop right now)** is exactly last night's one-board demo. Your working demo is untouched until you set it to 1.

## 1. What changed on the laptop (backups made)

| File | Change | Backup |
|---|---|---|
| `can_d1.c`, `can_d1.h` | **New.** Starts CAN0 and sends and receives 8-byte frames | none (new) |
| `dxl_step1_main.c` | Adds TEST_MODE 9, plus the CAN checks in TEST_MODE 7 (only when `USE_CAN_STOP 1`) | `dxl_step1_main_backup_1202_beforeCAN.c` |
| `sensors_d1.c/.h` | Adds `sensors_use_ultrasonics(false)`, so the brain board ignores the ultrasonic pins it doesn't have | `sensors_d1_backup_1202.c/.h` |
| `CMakeLists.txt` | Adds `can_d1.c` | `CMakeLists_backup_1202.txt` |
| `frdmmcxn947_cm33_core0/prj.conf` | Adds `CONFIG_MCUX_COMPONENT_driver.flexcan=y`, the same line Reece's CAN project has | `prj.conf.backup_1202` |

**Do one Pristine Build first** (right-click the project, then Pristine Build), because prj.conf and CMakeLists changed. If it fails, send me the **first** error line.

## 2. Wiring (USB unplugged)

**CAN: 3 wires between the two J10 headers.** Use a twisted pair for H and L if you have one (for example, one pair out of the CAT6 cable).

| Signal | Brain J10 | Motor J10 | Source |
|---|---|---|---|
| CAN_H | pin 1 | pin 1 | UM12018 Table 14, brain pin map v2 |
| CAN_L | pin 2 | pin 2 | same |
| GND | pin 4 | pin 4 | same |

- **Leave J10-3 empty.**
- **Termination is already on both boards.** The schematic (spf-90818_c, sheet 08) shows R98 + R102 = 124 Ω across H and L. Check it with the boards unpowered:
  - one board alone: ohmmeter from J10-1 to J10-2 reads about **124 Ω**
  - both boards wired together: about **62 Ω**
  - **Physical picture:** CAN is a transmission line. A resistor at each end soaks up the edge, like a matched load in RF, so bits don't reflect back and corrupt the next bit.

**ToF: move the ToF cable to the brain board's J8.** Use the same pin numbers as last night's guide: J8-1 3V3, J8-2 GND, J8-3 SCL, J8-4 SDA, and XSHUT on J8-8 (forward), J8-5 (left), J8-7 (right). The pins match on purpose, so the plug moves over unchanged.

**The ultrasonics stay on the motor board**, on the same pins as last night.

## 3. Build two programs from one project

1. **Brain:** set `#define TEST_MODE  9`, then Build. Plug in **only the brain board's USB**, then Flash.
2. **Motor:** set `#define TEST_MODE  7` and `#define USE_CAN_STOP     1`, then Build. Plug in **only the motor board's USB**, then Flash.
   - Flash one board at a time. With both plugged in, LinkServer asks which probe to use, and it's easy to pick the wrong one.
3. After that, plug both in. Each board gets its **own COM port**. Open two terminals at 115200: one is COM4, and you'll find the other in Device Manager.

## 4. Test order

### Step A: is the CAN link alive? (10 min, arm on 12 V is fine but not needed)
Power both boards. On the brain terminal you should see:
```
[CAN] CAN0 clock = 50000000 Hz (expect 50000000), 500000 bit/s, FD frames, no bit-rate switch
[TOF] side-left : ok, address 0x31        (one line per ToF)
S t=... CLEAR  ToF-F=143mm ToF-L=far ToF-R=far US-L=far US-R=far
C sent=25 not-acked=0 motor=running freezes=0 rx=24 TEC=0 REC=0 state=0
```
**Pass:** `sent` goes up by about 5 each line, `not-acked=0`, `TEC=0`, `REC=0`, and the state is `0`. `motor=running` shows up once the motor board is in its demo loop. Before that, and while you're teaching, it says `NONE` or `LOST`, which is normal because the motor board only talks to CAN while it's moving or pausing.

| Brain shows | Means | Check |
|---|---|---|
| `not-acked` climbing, `TEC` climbing to 128 and above, state 1 | Nobody is acknowledging our frames | Motor board isn't running TEST_MODE 7 with `USE_CAN_STOP 1`, or a wire is open (check H, L, GND) |
| `REC` climbing | Frames arrive but they're corrupted | H and L swapped, GND missing, or the two boards don't match (rebuild both) |
| `CAN0 clock = 0 Hz` | The clock setup failed | Send me the start-up text |
| `ToF ... NO answer` | Same as last night's guide | XSHUT wire first, then 3V3, SDA, SCL |

### Step B: teach the arm, then let the demo run
This is the same as last night (`s` / `p` / `d`). Before each move, the motor board waits for the CAN link to be OK. If the brain board is off, you'll see `>>> waiting to start pose 1: CAN: no frame from brain board yet`. **That's the fail-safe working**, not a bug.

The motor terminal also prints one CAN line each second:
```
C link=ok flag=clear ToF-L=65535 ToF-R=65535 ToF-F=143 rx=212 TEC=0 REC=0 state=0
```
`65535` means "no reading" (nothing in range).

### Step C: ToF freeze over CAN (the goal)
1. While the arm moves, hold your hand about 5 cm from a side ToF.
   - **Brain:** `>>> t=... sent flag FREEZE (ToF side-left 52 mm)`
   - **Motor:** `>>> FREEZE #1 ...: CAN STOP flag from brain (ToF L=52 R=65535 mm)`, and the arm stops.
2. Take your hand away.
   - **Brain:** `sent flag CLEAR`
   - **Motor:** `all clear, resuming in 3 s`, then `RESUME`.
3. **Link-loss test:** while the arm moves, pull the CAN_H wire (or press RESET on the brain board).
   - **Motor:** `FREEZE ... CAN link lost (no brain frame for 300 ms)`.
   - Reconnect it, and the arm resumes after 3 s.
4. The ultrasonics still work on the motor board exactly as last night (< 25 cm = FREEZE).
5. **Pass:** 10 ToF freezes in a row, each one stops the arm and resumes. Plus 2 link-loss freezes. And no freezes over 5 full cycles with nobody near it.

### Step D: lock it in for Thursday
- If it all passes, keep `USE_CAN_STOP 1` on the motor board. Save the file as `dxl_step1_main_SDD_FINAL_CAN.c`.
- **If CAN misbehaves on the day:** set `USE_CAN_STOP 0`, move the ToF plug back to the motor board's J8, and rebuild. That's last night's proven one-board demo.

## 5. Frame layout (for notes / poster)

| ID | Direction | Every | Bytes |
|---|---|---|---|
| 0x020 | brain → motor | 100 ms, and immediately when the flag changes | 0: flags (bit 0 = FREEZE), 1: counter, 2-3: side-left mm, 4-5: side-right mm, 6-7: forward mm (high byte first, 65535 = none) |
| 0x021 | motor → brain | 100 ms | 0: 1 = frozen, 1: counter, 2: freeze count |

- **Bus settings:** 500 kbit/s, CAN-FD frames, bit-rate switch off, 8 bytes, 11-bit IDs.
- **Where these come from:**
  - Rate, IDs, 100 ms heartbeat and 300 ms timeout: the 11/06 decisions and `integration/common/can_msgs.h`. IDs 0x020 and 0x021 are the heartbeat IDs there, and bit 0 = `HB_BRAIN_FLAG_FREEZE_REQ`, so D2 can grow straight from this.
  - **CAN clock = PLL0 150 MHz ÷ 3 = 50 MHz.** That's the same 50 MHz Reece's tested code used (he used PLL1 100 MHz ÷ 2), so the bit timing is the same. Our project runs from PLL0 (`clock_config.c`, `BOARD_BootClockPLL150M`), which is why the divider is different.
  - **Pins:** P1_10 = CAN0_TXD and P1_11 = CAN0_RXD, both ALT11. These are copied from Reece's `pin_mux.c` and match UM12018 section 2.5.

**What to say Thursday (honest):** the CAN part adds well under 20 ms between the brain seeing a hand and the motor board freezing. A frame takes about 0.25 ms on the wire, and the motor loop checks for frames every ~10-20 ms. That's a **design estimate, not measured**. To measure it, put a scope on brain J10-1 and the servo DATA line.
