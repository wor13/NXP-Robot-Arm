# FRDM tabletop lift observations, 2026-11-12

This is an observation log, not a qualified Cartesian trajectory. Motor order is 11, 12, 13, 1, 2, 3.

- Initial tabletop grip: measured `[2112, 2457, 2317, 1336, 2026, 978]`; jaw goal 910, jaw current about -44 mA. The operator identified this as today's tabletop ring position.
- With the arm supported and the ring returned to the table, all motors were powered down and back on. The FRDM `a` command verified P gains `[3200, 8000, 3200, 3000, 2000, 2000]`. `w 700` verified ID 12 Goal PWM 700. The hardware PWM limit read 885. The first `h` stopped at ID 2; the second `h` established holding torque on all motors at the new positions.
- Regrip: jaw goal 910, measured about 953, current about -265 mA initially. The operator reported that the ring rose slightly but continued touching the tabletop during the following small trials.
- Trial 1: `j 12 -5`; ID 12 measured 2443 to 2438. No visible lift.
- Trial 2: `j 12 -10`; ID 12 measured 2438 to 2429. No visible clearance.
- Trial 3: `j 13 -15`; ID 13 measured 2311 to 2297. Ring still touched the tabletop.
- Trial 4: `m 0 -10 -15 0 0`; ID 12 measured 2430 to 2420, ID 13 2297 to 2283. The operator reported the gripper pushed forward rather than lifting the ring. A side photo showed the elbow high and the forearm descending toward the jaw at table height.
- Recovery: `o` opened the jaw to about 1211, with current about 8 mA. `m 0 10 15 0 0` reversed the last coordinated trial to measured `[2074, 2429, 2296, 1382, 2027, 1211]`. The operator confirmed the empty pads were clear of the tabletop.
- Empty-jaw direction probes: `j 12 10` moved ID 12 from about 2429 to 2438 and the operator reported the pads moved down; `j 12 -10` returned. `j 13 5` moved ID 13 from about 2296 to 2302 and the operator reported the pads moved down; `j 13 -5` returned. `j 1 -10` moved ID 1 from about 1382 to 1374.
- Operator direction summary for this pose: decreasing the encoder goals for IDs 12, 13, and 1 raises the arm/jaw; increasing them lowers it. Specifically, the `j 1 -10` probe raised the yellow jaw. This describes vertical direction only. The negative ID 12/13 combination also moved the jaw forward. Horizontal effect and levelness after the ID 1 probe have not been recorded.
- The operator later reported that the pads were level and clear after the ID 1 negative probe. VS Code Serial Monitor subsequently showed additional user jogs on IDs 12, 13, and 1. The next live read was `[2074, 2409, 2296, 1375, 2027, 1212]` with all motors holding and the jaw open; levelness and ring alignment at this later pose have not yet been confirmed.
- The operator subsequently confirmed this later pose was level, centered on the ring, and clear of the table. FRDM `s0` stored arm goals `[2075, 2407, 2295, 1373, 2026]` and measured positions `[2074, 2409, 2296, 1375, 2027]` in RAM. `c` settled with jaw goal 910, measured 952, current about -253 mA, with all six motors holding and no reported hardware error. Slot `s0` will disappear on board reset.
- From `s0`, successive `m 0 -10 0 10 0` and `m 0 -20 0 20 0` commands raised the ring while the operator saw the pads remain level. At 110 counts of shoulder decrease and wrist increase, the operator estimated about 15 mm tabletop clearance and confirmed the ring remained secure. FRDM `s1` recorded arm goals `[2075, 2297, 2295, 1483, 2026]` and measured `[2074, 2301, 2298, 1485, 2026]`; jaw goal 910, measured about 952. This is an operator-estimated height, not sensor-measured Cartesian position.

The old Nov 11 tabletop pickup and fixed `v` route use different joint positions. Neither the current pose nor these trials establish a measured 5 mm vertical path. Do not replay the negative shoulder/elbow combination as a Cartesian lift.

## Verified route and repetition

- FRDM `s2` recorded arm goals `[2075, 2117, 2295, 1663, 2026]` and measured `[2074, 2120, 2300, 1665, 2026]`. The operator estimated the blue ring was about 100 mm above the tabletop, level and secure.
- Returning to `s0` and lifting directly to `s2` with one smooth `g2` move succeeded. `g0` returned directly to the tabletop, where the operator confirmed the ring was supported before opening the jaws.
- Ten further cycles ran under `repeat_lift.py`: open at `s0`, close on the ring, `g2`, `g0`, then repeat. The operator reported that all ten lifts and returns succeeded. The raw serial readings for all phases are in `repeat_lift_20261112_195300.jsonl`.
- Across that run, ID 12 was 45–46°C, ID 3 was 43–44°C, and gripped top jaw current was −236 to −220 mA. The final recorded state had the jaws open at `s0`, all torque enabled, and no reported motor errors.
- The route's goals, measured teaching references, and motor settings are preserved in `tested_tabletop_route_20261112.json` and compiled into `arm_d1.c`; `RESTORE_TESTED_LIFT.md` explains how to reload the FRDM RAM slots after a reset.
