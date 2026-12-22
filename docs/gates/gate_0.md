# Gate 0: build check for both targets, buy-in, and first boot (blueprint 7.4)

Status: **Part A open, Part B not started.** Tests 1 to 5 of Part A pass; test 6 (the app build) needs a Mac. Part B
needs a XIAO on a USB cable.

| Field | Value |
| --- | --- |
| Date | 2026-12-22 |
| Firmware and app | The commit that adds this file (on top of `main` cf1e9ba); `git log -1 -- docs/gates/gate_0.md` names it |
| Measured by | Claude Code, for Nachi, on a Linux build machine with ESP-IDF v5.5.6 and esp32-camera 2.2.0, built with `idf.py` and the flags of `platformio.ini`; CI repeats test 1 with `pio run` |

## Part A

| # | Test | Method | Result |
| --- | --- | --- | --- |
| 1 | Both targets compile | `split_fc`, `split_fc_sd`, `split_fc_full` (microSD, forward rangefinder, controller hook), `single_esp32`, and `single_esp32` with the controller hook | Pass. Exit code 0 for each. No warning from `firmware/src` or `firmware/include`. No warning about an unknown Kconfig symbol. |
| 2 | Target guards | `tg_build.h` compiled with both target macros, with neither, and with each option a single target cannot have | Pass. Both macros stop at line 5, neither at line 8; `TG_FEATURE_SD` on single at line 32, `TG_FEATURE_TOF` on single at line 38. Each target alone compiles. |
| 3 | Target separation | `xtensa-esp32s3-elf-nm -C` on each `topgun_firmware.elf` | Pass. Split images contain `SplitFcSerialOutput` (and `SdRecorder`, `TofVl53l1x` only with those options) and none of `MahonyFilter`, `RatePid`, `QuadXMixer`, `Icm42688`, `SingleEsp32FlightControl`. The single image contains those five and `SingleEsp32DshotOutput`, and none of `SplitFcSerialOutput`, `SdRecorder`, or `TofVl53l1x`. |
| 4 | Image size | Size report against the 0x300000 application partition | Pass. split 0xe7ce0 (30.2 %), split with microSD 0xff040 (33.2 %), split with every option 0x1000e0 (33.3 %), single 0xf2a20 (31.6 %), single with the controller hook 0xf61b0 (32.1 %). Limit 80 %. |
| 5 | Host suites | `tools/prepush.sh` suites 1 to 5 | Pass locally, except that suite 2 (`swift test`) runs on CI only, since the build machine has no Swift toolchain. See the Gate -1 record. |
| 6 | App build | `xcodebuild build -scheme TopGun` | **Not run**: needs a Mac. Every app Swift file passes a syntax parse, and `tools/gen_xcodeproj.py --check` passes. |

## Part B

Not started: needs the stage A parts. The tools for it are ready: `crsf_fc_sim.py` for tests 9 and 14 (it now also
answers the MSP status request of option I-22), and the `mock_app.py` scripts for test 12 in `tools/scripts/`:
`session.json`, `commands.json`, and `stale_packets.json` (plus `bench_smoke.json` and `link_loss_failsafe.json`).
Each script passes against `mock_drone.py` on both targets in `tools/tests/test_mock_roundtrip.py`.

| # | Test | Result |
| --- | --- | --- |
| 7 to 14 | As listed in 7.4 | Not run |

Note for test 7: the boot heap budget of 1.2.2 has no line for option I-9. With `TG_FEATURE_TOF` add the `tg_tof`
task (3 KB of stack) and the I2C master driver, and measure the margin on the `split_fc_full` image as well.
