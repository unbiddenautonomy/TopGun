# Gate -1: host simulation before any purchase (blueprint 7.2)

Status: **open**. Automated suites 1 to 5 pass. Suite 6, the 11 end-to-end checks, and the 9 vision and performance
checks need the Mac and the test iPhone and have not been run.

| Field | Value |
| --- | --- |
| Date | 2026-12-22 |
| Firmware and app | The commit that adds this file (on top of `main` cf1e9ba); `git log -1 -- docs/gates/gate_-1.md` names it |
| Measured by | Claude Code, for Nachi, on a Linux build machine (Ubuntu 24.04, g++ 13.3, Python 3.13, ESP-IDF v5.5.6) and on the GitHub `ubuntu-latest` runner |

## Automated suites

| # | Suite | Command | Result |
| --- | --- | --- | --- |
| 1 | Firmware `core/` logic | `pio test -e native`; locally the same files through `firmware/host_test` | Pass, local: 24 suites, 204 cases, also with AddressSanitizer and UBSan. CI: see the PR that adds this file. |
| 2 | Swift package | `swift test --package-path ios/TopGunKit` | CI on Linux: see the PR. Locally every Swift file passes a syntax parse only (no Swift toolchain on the build machine). |
| 3 | Python tools | `pytest tools/tests` | Pass, local: 104 tests |
| 4 | Cross-implementation vectors | Part of suites 1 to 3 | Pass: the vector tests of each suite, plus the table checks in `tools/tests` (parameters, event codes, Betaflight flag names, Settings rows) |
| 5 | Firmware compiles | `pio run -e split_fc -e split_fc_sd -e split_fc_full -e single_esp32` | Pass, local with `idf.py` and the same flags (see the Gate 0 record for sizes) |
| 6 | App unit tests | `xcodebuild test -scheme TopGun` on the test iPhone | **Not run** |

The blueprint counts 19 firmware suites and 12 Swift test files; the code has grown past both (24 firmware suites
with the options, and more Swift files), and every one of them is required.

## End-to-end checks with the app against `mock_drone.py`

**Not run**: each needs the app on the iPhone. The tools they use are in place and tested on their own:
`mock_drone.py` with every scenario of 7.2 plus `standoff` (I-9), `link_shaper.py`, `scene_renderer.py`, and the
`-TGDroneHost` launch argument of debug builds. `tests/test_mock_roundtrip.py` drives the mock drone with the mock
app for checks 5, 9, and 10 at the protocol level (link loss timing, the stall scenarios, every scenario's events).

| # | Check | Result |
| --- | --- | --- |
| 1 to 11 | As listed in 7.2 | Not run |

## Vision and performance checks on the iPhone

**Not run**: they need recorded clips (`ios/TopGun/TopGunTests/Fixtures`, format in its README) and the iPhone.

| # | Check | Result |
| --- | --- | --- |
| 1 to 9 | As listed in 7.2 | Not run |

## Findings

- The single-target roll step at the default `ANGLE_KP` 6000 takes 326 ms against the 250 ms criterion in
  `test_sitl_hover`; 8000 meets it. Open; see `docs/hardware_gated_values.md` 2.1.
