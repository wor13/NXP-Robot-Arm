# SDD tabletop ring demo from Serial Monitor

Build option: `PLEXUS_ARM_D1=ON`. The FRDM firmware holds the saved motor settings and poses; no PC motion script or Codex session is needed. Connect to MCU-Link VCOM at 115200 baud. Close other programs using the port.

## Startup

Place the empty arm at a mechanically supported, clear pose before applying motor power or pressing RESET. On a torque-off boot the firmware verifies all six motors, configures position P gains `1600, 1800, 1600, 2200, 1000, 1000` for IDs `11, 12, 13, 1, 2, 3`, sets Goal PWM `885`, enables holding torque at the current encoder readings, and loads the saved rest and corrected tabletop poses. It then commands the saved rest from the current encoder pose, without a start-position window. On a reset with all motors already torque-on, it first reholds the measured arm positions, keeps the existing gains and PWM settings, then commands rest. A loaded jaw or mixed torque state blocks the automatic return. Motor limits, following error, stalls, timeouts, and hardware faults still stop the motion. An open workspace does not rule out arm self-contact or a joint stop; observe the first return from each new start shape. Send `x` to stop motion.

If the FRDM USB starts before motor power, the controller retries initial setup every three seconds while it has no motor hold. Keep the arm supported and clear during this interval. Once it has established holding torque, a later motor bus fault latches a stop rather than silently retrying motion.

The saved rest arm counts are `2085, 750, 3096, 2458, 2101`. The corrected tabletop arm counts are `2059, 2390, 2318, 1326, 2049`. These are encoder positions; the controller has no sensor that measures ring height or table contact. A live motor timeout, fault, or lost torque prevents automatic motion.

Wait for `AUTO START READY` and send `r` to confirm all motors report torque `1` and error `0`. If the jaws are closed and empty, send `o` to open them. Keep the tabletop route clear.

On Dec 2, the reset-to-rest build was flashed. The subsequent `r` readback showed arm IDs `11/12/13/1/2` at `2083/746/3108/2467/2102`, against saved rest goals `2085/750/3096/2458/2101`; all six motors had torque on and hardware error zero. This verifies the flashed board reached rest. A reset from every possible arm shape has not been physically verified.

## Serial sequence

| Send | What happens |
| --- | --- |
| `T` | Move continuously from saved rest to the corrected tabletop pregrip. |
| `r` | Inspect actual positions, goals, torque, faults, and temperatures. |
| `E` | From open-jaw tabletop, run an **empty** profiled lift and return to an endpoint 90 shoulder/wrist encoder counts beyond the recorded lift. Watch for level pads and clearance. |
| `F` | After an `E` probe returns cleanly, confirm the higher endpoint for this FRDM session. The extra counts are an estimate, **not a measured 20 mm**. This requires a new loaded `N` trial and `B` confirmation. |
| `Y` | Confirm from your own view that the ring is between the open pads, the pads are clear of the board, and the upward route is clear. |
| `N` | One adaptive grip, partial lift, and return. The jaw **stays closed** at the bottom. This is the first loaded return check. |
| `B` | Only after visually confirming the ring fully rests on the board, open the jaws and mark this return route verified for the current FRDM session. |
| `A` | Repeat the verified tabletop lift cycle. After a successful `S`/`S1`/`S2` transfer trial, repeat the right-and-back transfer cycle instead. |
| `Z+` or `Z-` | With empty open jaws at tabletop, lift and rotate base ID 11 by 114 counts (about 10°). Test which sign moves physically right. The arm pauses raised. |
| `Z0` | Return from the raised empty rotated pose if the direction is wrong. |
| `ZB` | After confirming the raised rotation went right, lower empty jaws at the destination spot. |
| `ZV` | After checking the empty pads clear the board at the right spot, lift, rotate back, and lower at the original tabletop spot. This marks the empty route verified for this session. |
| `S` | After `Y`, grip the ring, lift, rotate right, and lower while keeping the jaws closed. Stop for a visual support check. |
| `S1` | Only after confirming the ring fully rests at the right spot, open, regrip, lift, rotate back, and lower with jaws still closed. |
| `S2` | Only after confirming the ring fully rests at the original spot, open the jaws and mark the loaded transfer verified. Then `A` repeats the full right-and-back cycle. |
| `x` | Stop during any motion. Send `x` from Serial Monitor, with Enter if idle. Healthy arm motors hold current positions; the jaw keeps its holding goal. |
| `K` | Clear a latched stop after inspection and a healthy motor readback. It never resumes a cycle automatically. |
| `J` | At supported tabletop with empty, open jaws, set ID 12 P gain to `1800` for a shake check. |
| `I` | At the same pose, restore the earlier ID 12 P gain of `2240`. |

The tested lift checkpoint is arm counts `2059, 2210, 2318, 1506, 2049`, previously observed with a larger ring about 30–60 mm above the board. The proposed higher checkpoint is `2059, 2120, 2318, 1596, 2049`. The 90-count extension is an estimate from the rough visual height range; measure the actual height before calling it 20 mm higher. The new right-side route rotates only the base at the raised checkpoint; it is an arc, not Cartesian translation. At the right spot it uses the original tabletop joint angles and assumes the board surface has the same height. The right-side route has not yet been physically rehearsed.

For a rightward transfer after a reset, with the ring resting at the original spot and jaws empty/open, send `Z+` and inspect the raised direction. `Z+` captures the measured starting encoders, which become the return and right-side lowering reference for this session. If it moved left, send `Z0`, then `Z-`. Once the raised jaws moved right, send `ZB` and inspect the pad clearance and destination. Send `ZV` only if the destination is suitable; it returns empty to the original spot. Center the ring, send `Y`, then `S`. Confirm right-side board support before `S1`; confirm original-side board support before `S2`. Only then send `A` for continuous right-and-back cycles. To use the higher checkpoint, run an empty `E`/`F` first. During automatic cycles, the controller checks motor and jaw feedback but has no sensor proving that the ring is supported before each release. Keep the demo observed and send `x` to stop; after any stop, re-establish the route and loaded trial before repeating.

Dec 2 status: the transfer code was built and flashed, but the rightward path was **not** exercised. The user paused that route. On the flashed board, a reset from tabletop stopped when ID 12 lagged its rest command; all motors retained torque and reported hardware error zero. After a healthy `K`, a small `g0` tabletop correction timed out with ID 12 about 15 counts off its saved arrival reference. A 10-count upward ID 12 jog produced no encoder movement; its final readback was position `2413`, goal `2401`, PWM `-169` of `885`, temperature `38 °C`. The jaws were opened to raw `1212`. No loaded transfer or repeat was run. Resolve the shoulder lift and verify the empty right destination before using `Z`, `S`, or transfer repetition.

The demo lift now writes the final shoulder and wrist goals once in a synchronized packet and lets each motor generate a continuous velocity profile. Feedback continues throughout the move and still latches a stop on a motor fault, stalled encoder, excess trajectory error, temperature guard, or `x`. The grip, lift, descent, and release remain distinct actions.

The firmware accepts ASCII ETX (`0x03`) as a stop, which some terminals send with Ctrl+C. VS Code Serial Monitor may handle Ctrl+C locally rather than transmit it. For a dependable stop in that monitor, send `x`; test the exact terminal's Ctrl+C behavior during an empty rehearsal before relying on it. Disconnecting the monitor does not stop a running cycle.

The repeat stops on motor feedback or temperature guards, an operator stop, or a grasp width that differs substantially from the verified ring. The jaw contact check uses current and encoder lag, so it cannot prove the ring is retained or fully supported by the board. Keep a person watching the demo. If a load-bearing motor shuts down, firmware cannot hold that joint; mechanically support the arm.

After a reboot, the manual trial and `B` confirmation must be repeated before `A`, even though the motor poses and settings are compiled into firmware. To use the higher endpoint after reboot, repeat the empty `E` probe and `F` confirmation first, then `Y`, `N`, and `B`. This prevents an unverified loaded return from being repeated unattended.

## 2026-11-30 bench check

The final firmware built and flashed to the FRDM. The first motor reads timed out on all six IDs; reseating both 3-pin cables at the SMPS2DXL restored communication. With the arm supported, all six then reported torque on and hardware error zero. Live diagnostics showed ID 12/13/1 P gains `2240/1600/2200` and Goal PWM `885`. The saved rest move initially reached the physical rest shape but its old wrist arrival reference timed out. The arrival reference was corrected to the observed wrist raw `2467`; a new `g3` rest check completed. The empty `T` route then completed at actual arm raw `2063, 2394, 2324, 1331, 2050` with open jaw raw `1212`, torque on, no hardware errors.

The first loaded one-command `N` trial gripped the ring at jaw raw `1055` and about `-125 mA`, then stopped because ID 12 lagged the commanded lift. The healthy joints reheld the ring. The arm returned to tabletop with `g0`; the operator confirmed the ring fully rested on the board before opening the jaw. The loaded demo sweep was slowed to one encoder count per 20 ms frame and reflashed. A second `N` trial gripped at raw `1055`, reached the partial-lift checkpoint, and returned to tabletop without a motor fault. The operator confirmed a clean return, then `B` opened the jaw and enabled repeat for this FRDM session. Final `r` reported tabletop arm raw `2060, 2396, 2322, 1331, 2049`, open jaw `1212`, all torque on, and all hardware errors zero. The continuous `A` command has not yet been run; its first repeated cycle should be watched closely. The demo remains at tabletop, ready for the user to start `A` in Serial Monitor if the ring is still centered and the path clear.

The later profiled build uses one synchronized goal packet for each lift or descent. The first empty `E` probe rose smoothly and level but its old shoulder arrival reference timed out at a steady 19-count load offset. Its return was completed with the earlier bench profile, then the new arrival reference was flashed. A second empty `E` rose and returned cleanly; the operator confirmed smooth, level clearance and sent `F`. The loaded extended `N` then gripped at raw `1055` and about `-124 mA`, reached the extended checkpoint, and returned without a motor fault. The operator confirmed secure, smooth, level motion and full board support; `B` opened the jaws. Final `r` showed raw `2061, 2395, 2321, 1329, 2049, 1212`, all torque on, errors zero, shoulder temperature 41 °C. The extra height has not been measured in millimeters. The continuous `A` loop is ready for the user to start in Serial Monitor but has not yet been run with the profiled build. See `config/sdd_profiled_extension_20261130.json`.

The operator later reported shaking throughout descent and identified ID 12 as the apparent source. Slowing descent profile velocity from 3 to 2 did not remove it. At supported tabletop with open, empty jaws, J reduced only ID 12 P from 2240 to 1800. One empty E lift and return completed without fault; the operator reported less shake with level, clear jaws. One loaded extended N then gripped at raw 1055 and about -124 mA, reached the top, and returned without fault. The operator again reported less shake and confirmed the ring fully supported before B opened the jaw. P=1800 is now the compiled cold-start default. The build was flashed, and live readback showed ID 12 P=1800, all six motors holding, and no hardware errors. Ten continuous loaded cycles remain untested. Flashing clears the E/F/Y/N/B session confirmations.
