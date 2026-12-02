# Third-party code

| Files | Origin | License |
|---|---|---|
| `vl53l0x.c`, `vl53l0x.h` | C port of Pololu **vl53l0x-arduino** (github.com/pololu/vl53l0x-arduino), which is itself based on ST's VL53L0X API (STSW-IMG005, UM2039) | MIT (Pololu) + ST's BSD-style notice. **Copy the full text of that repo's `LICENSE.txt` into this folder before making the repo public-facing.** |
| `CMakeLists.txt`, `CMakePresets.json`, `Kconfig`, `prj.conf`, `example.yml`, `frdmmcxn947_cm33_core0/**` | NXP MCUXpresso SDK 26.06, example `driver_examples/lpflexcomm/interrupt_transfer` (frdmmcxn947) | BSD-3-Clause (NXP), headers kept |
| `can_d1.c` | Based on the team's tested FlexCAN code (from the NXP SDK `flexcan/interrupt_transfer` example) | BSD-3-Clause (NXP example) |

Everything else (`dxl*.c/h`, `fake_servo.*`, `sensors_d1.*`, `dxl_step1_main.c`) is team code.
