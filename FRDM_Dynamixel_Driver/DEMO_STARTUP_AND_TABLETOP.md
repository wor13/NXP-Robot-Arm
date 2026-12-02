# FRDM tabletop demo controls

Firmware build: `PLEXUS_ARM_D1=ON`. Serial terminal: MCU-Link VCOM at 115200 baud.

## Startup

Current startup behavior is documented in [SDD_SERIAL_DEMO.md](SDD_SERIAL_DEMO.md). The notes below describe the earlier guarded startup trials and their observed results; their 25-count window and torque-on reset behavior have since changed.

Before powering the motors, mechanically support the arm and keep the jaws and hands clear. On boot with all six motors torque-off, the firmware checks motor models, mode, faults, motion, and position; applies P gains `1600, 2240, 1600, 2200, 1000, 1000` and Goal PWM caps `885`; establishes torque at the measured encoder positions; and loads the recorded poses. It automatically moves to rest only from within 25 raw counts of saved rest (IDs 11/12/13/1/2 = `2085, 750, 3096, 2458, 2101`) or either physically rehearsed empty staging pose (`2030, 748, 3170, 2941, 2027` or `2073, 747, 3167, 2927, 2053`). From any other stationary, healthy pose, it holds the measured position and prints that no verified route to rest exists. A failed preflight refuses automatic motion. If motors are already holding during an FRDM reset, the firmware preserves their goals and does not rewrite gains or return to rest.

The staging-to-rest route was observed physically clear on Nov 23, but its first arrival check timed out with IDs 13 and 1 about 14–18 counts from the taught rest references. The updated arrival reference was tested successfully on Nov 25 as described below. The 885 cap is the maximum allowed PWM ceiling; it does not prevent overload and allows more motor heating and jaw pressure. The revised arbitrary-pose hold branch was flashed and tested on Nov 25 from a supported torque-off pose at raw `2073, 747, 3167, 2927, 2053`. All six motors established torque at their current readings without motion or faults. Live diagnostics showed ID 12/13/1 P gains `2240/1600/2200` and Goal PWM `885`. With the path confirmed clear and jaws empty, `g3` then returned from that pose to within 12 counts of saved rest, and the operator confirmed the correct physical rest shape. The second staging reference was built and flashed; the arm continued holding at rest after the flash. Automatic travel from the second staging pose on a future power-on has not yet been separately tested.

On the Nov 23 flash test, switching torque off let the arm sag to raw arm counts `2081, 748, 3171, 2960, 2108` despite a support. This was outside both taught startup windows, so the firmware correctly kept torque off. The `b` command then verified the requested P gains and Goal PWM 885 on all six motors. Automatic torque-on and return to rest remain untested until the unpowered arm is held near a taught start pose.

On Nov 25, a supported empty startup from raw arm counts `2048, 746, 3166, 2916, 2045` passed the staging check. An FRDM reset automatically established holding torque and returned to raw `2082, 747, 3108, 2471, 2101`, within 13 counts of all saved rest goals. All six motors reported torque on and hardware error 0. Live ID 12, 13, and 1 diagnostics confirmed P gains `2240, 1600, 1000` and Goal PWM `885`; the `b` setup command verified all six before reset. The operator confirmed the physical resting shape was correct and stable, without contact or shaking. This test restarted the FRDM while motor power was present; connecting motor power after the FRDM has already booted still requires an FRDM reset to run automatic startup.

The empty rest-to-tabletop sweep to the **earlier** tabletop pose completed one physical rehearsal on Nov 25; see `config/rest_to_tabletop_20261125.json`. The larger-ring tabletop pregrip was retaught with the OpenRB-150 later that day at raw arm counts `2059, 2390, 2318, 1326, 2049`. Its rest-to-tabletop sweep was physically rehearsed once on the FRDM with wrist ID 1 P=2200; the operator observed level, centered pads clear of the board. See `config/tabletop_pregrip_openrb_20261125.json` and `config/rest_to_new_tabletop_20261125.json`.

## Serial commands

| Command | Action |
| --- | --- |
| `r` | Read encoder, goal, torque, error, and temperature for all six motors. |
| `T` | From saved rest with empty open jaws, move continuously to the newly taught tabletop pose. One empty physical rehearsal succeeded at wrist P=2200. |
| `c` | Close the jaws on a ring seated between both pads at the tabletop pose. Verify the physical grip. |
| `C` | At tabletop with the jaw open, close in four-count steps until sustained current and encoder lag indicate contact. Stop early at 450 mA; verify the physical grip before lifting. Intended for rings of different widths. |
| `U` / `D` / `v` | Disabled in the revised source until a safe lift and return are taught from the new tabletop pose. |
| `o` | Open the jaws after the ring is supported. |
| `x` | During arm motion, latch safe stop and command healthy arm motors to hold their current encoder positions. |
| `K` | After inspecting and clearing a stop, verify all motors healthy, torque-on, stationary, and near their holding goals; clear the stop latch. Reissue the intended motion explicitly. |

## Safe-stop demonstration

While an arm path runs, a motor that stops advancing while its goal gets more than 24 counts ahead for 0.75 seconds triggers a latched safe stop. Hardware faults and torque loss also stop the path. The firmware attempts to hold **healthy** arm joints at their current readings and retains the jaw holding goal. At idle, it continues reading all six motors and latches on a fault or excessive arm holding error.

A motor that has shut down on overload has no torque and **cannot be frozen in software**. Mechanically support the arm before intentionally resisting it. The demonstration must stop before servo shutdown; a latched hardware shutdown requires motor reboot and a new supported hold. The firmware does not automatically resume when a reading clears, because releasing an obstruction does not verify that the path is safe. Use `K`, then explicitly retry.

On Nov 25, the fixed `c` close timed out against a larger ring at jaw raw 1046, goal 910, and about 570 mA. The jaw was opened to unload it. The new `C` command then detected contact at raw 1058, goal 1004, and about 125 mA; a later read showed about 120 mA, torque on, no faults. The operator confirmed both pads gripped the ring cleanly without board contact. A slower lift reached the old top checkpoint with the ring secure, but return motions repeatedly safe-stopped on ID 1. The user identified the earlier tabletop pose as incorrect and taught a higher, board-clear pose with the OpenRB-150. See `config/larger_ring_adaptive_grip_20261125.json` and `config/tabletop_pregrip_openrb_20261125.json`.

## Work still to teach

Verify the revised wrist P=2200 startup profile after the next torque-off setup. Teach and validate a new lift and return from the corrected tabletop pose before re-enabling `U`/`D` or any repeat cycle. The right-side placement pose and its paths are not saved yet. No collision, force, or ring-retention sensor is installed.
