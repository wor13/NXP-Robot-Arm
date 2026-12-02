# Run the corrected tabletop pickup from the FRDM serial monitor

Use the MCU-Link VCOM port (currently COM3) at 115200 baud. Stop any other program holding the port. Send each command followed by Enter, wait for its completion message, then send `r` and inspect torque, errors, temperatures, and encoder tracking. Keep the arm supported when power or torque is off. Encoder counts are not millimeters.

## Historical lift checkpoint (2026-11-25)

Earlier on Nov 25, the larger ring was gripped and suspended roughly 30–60 mm above the board. The arm's holding goals for IDs 11/12/13/1/2 were `2059, 2210, 2318, 1506, 2049`; jaw ID 3 goal was `1004`. This is a historical checkpoint, not the current arm state. Later the arm was repositioned, and an FRDM startup read showed raw `2073, 747, 3167, 2927, 2053, 973` with torque on. Always send `r` before a motion. Only use the return commands below if the displayed goals match the historical checkpoint and the physical ring/path match it.

To return from **this exact checkpoint** to the corrected tabletop pickup pose, send each command separately:

```text
m 0 90 0 -90 0
r
m 0 90 0 -90 0
r
```

The bottom arm goals should then be `2059, 2390, 2318, 1326, 2049`. Confirm the ring is fully supported by the board before sending `o` to open the jaw. If the ring is still suspended or a joint stopped tracking, keep the jaw closed and inspect it.

## Repeat a supervised partial lift

At the corrected tabletop pose, with the larger ring centered between open pads, pads off the board, and the path clear:

```text
C
r
m 0 -30 0 30 0
r
m 0 -60 0 60 0
r
m 0 -90 0 90 0
r
```

`C` closes until current and encoder lag indicate ring contact. Check that both pads grip the ring itself before lifting. The three lift commands were physically observed to hold this larger ring level at the 180-count checkpoint. To descend, use the two return commands above and confirm board support before `o`. Do not use the old `U`, `D`, `v`, or `repeat_lift.py` route: they refer to the previous tabletop pose. The new 100 mm endpoint and repeated automatic cycle have not been verified.

## Other console commands

- `r`: read all motors. `d`: read shoulder, elbow, and wrist output and gains.
- `L`: reload the saved corrected tabletop pose (`s0`) and rest pose (`s3`) into FRDM RAM without moving.
- `T`: move from the taught rest pose to corrected tabletop pregrip with empty open jaws. This empty route was physically rehearsed once at wrist P=2200.
- `b`: apply saved gains `1600,2240,1600,2200,1000,1000` and Goal PWM `885` to IDs `11,12,13,1,2,3` while torque is off and the arm is supported. The revised firmware was flashed and built; the next torque-off startup readback is still pending.
- `h`, then `y`: establish holding torque at the *current* encoder readings while the arm is supported.
- `x`: cancel an active arm wait and latch safe stop. `K`: clear a latched stop only after inspecting the arm and confirming the motors are healthy. No automatic retry occurs.
- `z`: disable all torque for supported hand teaching.

If a motor flashes red, loses torque, overheats, or the arm contacts the board, stop the sequence and support the load. A servo that has shut down cannot be held by software.

Details and current encoder record: `config/larger_ring_new_tabletop_partial_lift_20261125.json`.
