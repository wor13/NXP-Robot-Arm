# Restore the tested tabletop ring lift

The successful Nov 12 route is saved in `tested_tabletop_route_20261112.json`.
The ten-cycle evidence is in `repeat_lift_20261112_195300.jsonl` (42 readings:
start, four phases per cycle, final open). The operator confirmed all ten
lifts and returns succeeded. The ring was near 100 mm at the top, stayed level
and secure, and was returned to the board. The final logged state had all six
motors holding, no errors, and the jaw open at the tabletop pose.

## After resetting or flashing the FRDM

1. Keep the arm mechanically supported. Check the ring, tabletop, cable path,
   motor power and the board's serial connection. Open MCU-Link VCOM at 115200.
2. Send `r` to read all six IDs. The tested route uses IDs 11, 12, 13, 1, 2,
   and 3 in Mode 3. Mode 3 encoder coordinates can change when torque is
   enabled, so compare the current physical pose and encoder values before
   using any saved goal.
3. With torque off and the arm supported, choose settings for the intended
   task. `b` restores the Nov 17 moderate P gains (1600, 1600, 1600, 1000,
   1000, 1000) and Goal PWM 700 on all six. Those settings were verified by
   readback but have **not** been tested through the ten-cycle ring lift.
   The Nov 12 ten-cycle run used higher P gains (3200, 8000, 3200, 3000,
   2000, 2000), restored by `a`, with ID 12 Goal PWM 700 via `w 700`.
   Motor RAM settings may remain after an FRDM flash, so inspect before
   changing them.
4. With the arm supported and the jaws clear, send `h`, then `y`, to establish
   holding torque at the *current* pose. Confirm with `r` before motion.
5. Send uppercase `L`. It restores `s0` (tabletop), `s1` (intermediate),
   `s2` (top), and the separately taught Nov 17 resting `s3` to FRDM RAM
   **without moving the arm**. The saved C constants and JSON contain the
   same goals and measured encoder references.
6. Compare the live encoder readings and the physical arm with the saved pose
   nearest its current location. If the setup, ring placement, tool, or encoder
   reference has changed, realign and test a short empty motion before using
   `g0` or `g2`. `g0` and `g2` move the arm; `L` does not.
7. At the confirmed tabletop pose with the ring seated between open pads,
   `c` grips, `g2` runs the tested lift, `g0` returns, and `o` releases once
   the ring is fully supported. The Python `repeat_lift.py` supervisor reads
   the JSON goals and can repeat the same cycle while checking motor status.

The route moves joint targets along a smooth interpolated path. Its ~15 mm
and ~100 mm heights were operator estimates, not independent XYZ measurements.
The jaw current and encoder readings do not by themselves prove ring retention.
The old `v` tabletop route and `R` resting route are separate; `R` is disabled
after an earlier limit contact.
