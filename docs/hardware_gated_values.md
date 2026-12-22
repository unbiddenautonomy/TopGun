# Hardware-gated values, open findings, and implementation notes

This file lists every figure in the code that is a starting point until a Section 7 gate measures it on hardware,
the one finding from the simulations that needs a decision, and the places where the implementation had to read
the blueprint one way among several. Search the code for `GATE-` to find each site.

## 1. Values that wait for a gate

Nothing here is a measured value. Each stays as written until its gate passes, and the gate record stores the
measured replacement.

### Firmware parameters (`firmware/src/core/param_store.cpp`)

| Id | Name | Default (split / single) | Range | Gate that sets it |
| --- | --- | --- | --- | --- |
| 8 | `HOVER_THR_DEFAULT` | 2300 / 2600 | 1000 to 6000 | Gate 2 test 8 and Gate 4 test 3 measure hover throttle |
| 13 | `BATT_R_COMP_MOHM` | 60 | 0 to 200 | Gate 2 test 9 measures the pack and wiring resistance |
| 17 | `CAM_XCLK_KHZ` | 20000 | 10000, 16000, 20000 | Gate 3 test 5 picks the camera clock that least disturbs Wi-Fi |
| 21 | `VBAT_ADC_SCALE_PPM` | 1000000 | 900000 to 1100000 | Gate 2 test 6, two-point ADC calibration (single target) |
| 22 | `VBAT_ADC_OFFSET_MV` | 0 | -300 to 300 | Gate 2 test 6, as above |
| 23 to 31 | `RATE_ROLL/PITCH/YAW_KP/KI/KD` | 30000, 150000, 300 (roll, pitch); 40000, 200000, 0 (yaw) | see table | Gate 2 test 15 tunes rows 23 to 34 on the string rig |
| 32 | `ANGLE_KP` | 6000 | 1000 to 12000 | Gate 2 test 15. See finding 2.1. |
| 33 | `GYRO_LPF_HZ` | 100 | 40 to 250 | Gate 2 test 15, after the vibration check of Gate 2 |
| 34 | `DTERM_LPF_HZ` | 60 | 20 to 150 | Gate 2 test 15 |
| 36 | `IMU_ALIGN` | 0 | 0 to 7 | Gate 2, the orientation check of 4.2 |
| 38 | `FC_ATT_SIGNS` | 2 | 0 to 7 | Gate 1 test 7 confirms the attitude signs from Betaflight |

### Firmware constants

| Where | Value | Gate |
| --- | --- | --- |
| `hal/single_esp32/icm42688.cpp` | Every ICM-42688-P register address and value: bank select 0x76, `PWR_MGMT0` 0x4E, `GYRO_CONFIG0` 0x4F, `ACCEL_CONFIG0` 0x50, the anti-alias settings in banks 1 and 2, `WHO_AM_I` 0x47 | Gate 2: the read-back at step 10 of bring-up and the Gate 2 checks confirm each one against the datasheet revision on the actual part |
| `hal/single_esp32/vbat_adc.cpp` | Divider 100 kΩ over 33 kΩ, so the pack is 133/33 times the pin voltage | Gate 2 test 6 measures the real divider; parameters 21 and 22 absorb the error |
| `core/forward_standoff.h` (I-9) | No forward pitch below 1.5 m, 3° back below 1.0 m (the figures of I-9), 100 mm hysteresis, FAULT after 250 ms without a good reading | Gate 4 with the sensor fitted: walk a wall towards the hovering drone in Zoom and check the stop and the back-off against a tape measure; Gate 6 test 6 repeats it with a person |
| `core/vl53l1x_uld.cpp` (I-9) | ST's ULD default configuration, long distance mode, 33 ms timing budget and period; signal-fail and out-of-bounds readings count as "nothing ahead" | Gate 4 bench: `stats` shows `tof` readings at about 30 Hz, range within 5 % at 0.5, 1.0 and 1.5 m on a white and a dark target, indoors and in daylight |
| `hal/split_fc/split_fc_serial_output.cpp` (I-22) | One 9-byte MSP request every 500 ms while disarmed, right behind an RC frame | Gate 1 test 6: the RC frame interval stays inside its limits with the requests on, and `fc_arm` shows the flags |
| `core/camera_zoom.cpp` (I-25) | The 2x sensor windows for OV2640, OV3660, and OV5640: mode, offsets, totals, binning, and scaling per profile, derived from esp32-camera 2.2.0's own window tables and `set_framesize()` rules (section 5.2) | Gate 3, per sensor fitted: a test chart at 1x and 2x shows a centred crop of half the width and height, the image is clean after the switch, and the 2x frame rate per profile is recorded |

### App constants

| Where | Value | Gate |
| --- | --- | --- |
| `TopGunKit/Assist/AssistPlanner.swift`, `PlannerConfig.hfovDeg`, `vfovDeg` | 62° and 48° | Gate 3 measures the drone camera's field of view at 640 x 480 |
| `PlannerConfig.fov(zoom:)` (I-25) | About 33.4° x 25.1° at 2x, computed from the two placeholders above | Follows from the Gate 3 field of view; Gate 3 also checks the 2x field against it |
| `TopGunKit/Policy/HeightCeiling.swift` (I-7) | Orange from 25 m, red and a banner at 30 m, 1 m hysteresis | Not a gate value: the 30 m ceiling is the self-imposed limit of 0.4. Gate 6 test 16 checks the barometer height against a known height |
| `TopGun/Vision/ObjectTracker.swift` and `PlannerConfig.lostConfidence` | Tracker confidence 0.3 (lost) and 0.5 (green) | Gate -1 vision check 3: `ObjectTrackerClipTests` replays recorded clips and must show these separate held and lost targets before any flight |
| `TopGun/Vision/ObjectTracker.swift` | Seed box height 0.20, re-seed every 200 ms, lost after 250 ms | Gate -1 vision checks 1 and 2, same clips |
| `TopGunKit/Gesture/GestureClassifier.swift`, `ClassifierConfig` | Every ratio threshold | Gate -1 vision checks 4 and 5 with the hand clips (`HandPoseClipTests`) |

The clip tests skip until clips are added under `ios/TopGun/TopGunTests/Fixtures` (format in its README).

## 2. Open finding

### 2.1 The roll step at the default `ANGLE_KP` misses the 250 ms criterion in simulation

`firmware/test/test_sitl_hover` runs the single-target stack in closed loop with the host simulator. With the
starting gains of 4.4 (`ANGLE_KP` 6000, a 1/6 s angle-loop time constant), a 10° roll step reaches 9° at about
326 ms. The criterion of the `test_sitl_hover` host test (5.9) and of Gate 2 test 15 is 250 ms with under 20 %
overshoot. At `ANGLE_KP` 8000 the same stack meets it.

The default was left at 6000, because the blueprint names it and Gate 2 test 15 is where gains get tuned on the
real airframe. The simulation test asserts the 6000 case against a looser bound and the 8000 case against the real
criterion, so both facts stay visible. Decide at Gate 2 whether to start the tuning from 8000.

## 3. How the implementation reads the blueprint

Places where the contracts left a choice. Each is the most likely reading; none changes a contract.

### Firmware

- Small helpers that several modules share live in `core/` (`byte_io.h`, `filters.h`, `event_ring.h`).
  `app/shared_state.h` holds the cross-core state, and the mailboxes are passed by reference.
- `UsbConsole::begin()` installs the USB Serial/JTAG driver, so console reads never block.
  `Orchestrator::onCore1` runs the driver start-up that must happen on core 1.
- During the boot quarantine of the split target, `forceStop()` records the stop but sends nothing, because the
  quarantine covers every transmission to the flight controller.
- The camera streamer exposes a frame tap, which the microSD recorder uses. With `WIFI_CHANNEL` 0 the access
  point scans the 13 channels in station mode and picks one before it starts beaconing.
- Host builds add `-Isrc/core`. `firmware/host_test` is a small CMake runner for the same Unity suites, used where
  PlatformIO is not installed. ESP-IDF components use `PRIV_REQUIRES`, and the target is passed with
  `idf_build_set_property(TG_TARGET ...)`.
- The Python mock drone simplifies the flight dynamics to what the app checks need.

### iPhone app

- `GoldenVectors.swift` sits in the package sources, so the app's tests and the package tests share one copy of
  the vectors written by `tools/tglp/vectors.py`.
- `CommandTracker` adds `noteBurst` and `cancel`. `SequenceTracker` takes the current time as a parameter.
- `DroneLink` and `HandPoseDetector` take their dispatch queue in `init`, so the composition root can share
  `tg.link` with `WiFiMonitor` and `tg.vision.hand` with the front camera.
- `SetpointChannel` lives in `SetpointPump.swift`. `VideoGeometry` carries the picture rectangle from
  `VideoLayerView` to the overlay. `ControlCoordinator.snapshot()` is nil until the first setpoint.
- `GestureContext` adds `suppressedByTouch`, `cameraError`, and `cameraPermitted`, so the gesture panel can say
  why gestures are off. `AssistControlSource.sessionChanged` reads the CAMERA and ATTITUDE_25HZ capabilities.
- The decoder copies each VideoToolbox picture into a threshold-limited pool, so the pool limit is exact.
  `FrameAssembler.reset()` keeps its counters. The gesture debouncer empties its window after 300 ms of silence.
- The hands-free guard of 4.8 counts from the later of the last stick touch and the moment its conditions became true.
- `DegradePolicy` blocks engaging assist while any rule that cancels assist is active.
- The background LAND burst is issued only by the degrade policy's `sceneBackground` action, so it is never sent twice.
- A logged airframe mass of 250 g or more fails preflight. An unknown phone battery level is a warning.
- Touches belong to the sticks while flying, so target selection has its own mode: the Target button in the assist
  panel lets the next tap or drag on the video pick the target, and a long press in that mode clears it.
- Orbit speed and lean (`omegaStarDps`, `thetaOrbitDeg`) and the stick limits are kept between launches.
  Gestures are still off at every launch (4.8).
- The Xcode project is generated by `tools/gen_xcodeproj.py`, so it can be checked without a Mac
  (`tools/tests/test_gen_xcodeproj.py`). The bundle id `com.example.topgun` is a placeholder; set your own and your
  team in Xcode before signing.

## 4. What was and was not run before this commit

Local runs are on the build machine; CI is one manual run of `.github/workflows/ci.yml` on `ubuntu-latest`.

| Suite | Status |
| --- | --- |
| Firmware host tests (`core/`, 24 suites, 204 cases), normal and with sanitizers | Pass, local (CMake runner with the Unity shim) |
| `pio test -e native` (real Unity 2.6.1) | CI, once per PR |
| ESP-IDF 5.5.6 builds: split, split with microSD, split with every option (`split_fc_full`), single, single with the physical-controller hook | Pass, local. Sizes in `docs/gates/gate_0.md` |
| `pio run -e split_fc -e split_fc_sd -e split_fc_full -e single_esp32` | CI, once per PR |
| `pytest tools/tests` | Pass: 104 local |
| `swift test --package-path ios/TopGunKit` | CI (Linux) only: the build machine has no Swift toolchain |
| `xcodebuild build` and `xcodebuild test` (app target) | Not run: needs a Mac. Every app Swift file passed a syntax parse only. |

The first CI run found 6 failing cases that the local runner had passed: Unity's `TEST_ASSERT_GREATER_THAN` family
casts its arguments to an integer, so a float threshold such as 0.4f became 0. Float comparisons now use the
`_FLOAT` forms, and the shim refuses a floating-point value in an integer assertion at compile time.

Run `tools/prepush.sh` on a Mac with the test iPhone attached (`TG_DEVICE=...`) to close the last row.

## 5. Options I-7 and I-25 (section 6 has I-22, I-9 and I-23)

### 5.1 I-7 barometer height

- **Finding: Betaflight 4.5 never sends the CRSF barometric altitude frame (0x09).** Its `telemetry/crsf.c` has no
  0x09 frame at all. Betaflight 2025.12 and 2026.6 send it (altitude, then a vertical-speed byte, 3 bytes) in the
  10 Hz telemetry schedule on any build with a barometer, as long as `telemetry_disabled_altitude` is OFF, which is
  the default. So I-7 needs Betaflight 2025.12 or newer, although D5 allows 4.5. `docs/betaflight_cli.txt` sets
  the flag explicitly and says how to check.
- The firmware already met the I-7 contracts (decode, `alt_cm` zeroed at arming, `BARO` capability, the vario gate
  of the hover estimator). This change adds a test for the 3-byte frame and a second `stats` console line with the
  feedback counters (`att`, `vbat`, `alt`, `alt_cm`), which is how Gate 1 test 6 sees whether baro frames arrive.
- The HUD shows height whenever telemetry carries it, not only when the HELLO_ACK capabilities had `BARO`: the
  first baro frame can arrive after the session started. Height turns orange from 25 m and red at 30 m, and a
  "height limit" banner shows above 30 m (after the battery warning in priority).
- `crsf_fc_sim.py --baro [--baro-offset-m X]` sends the frames with a throttle-driven height model.
  `mock_drone.py` reports height and `BARO` on the split target only, and `--no-baro` models a 4.5 flight
  controller.

### 5.2 I-25 digital zoom

- **How the windows were derived.** Each 2x window is a centred crop of half the width and half the height of the
  profile's normal field, at the same output size. The normal field is what esp32-camera 2.2.0's `set_framesize()`
  sets; `cameraNormalWindow()` mirrors it and the host tests check every zoom window against it (half the area,
  same centre, no upscaling).
  - OV2640: the next finer DSP mode with the same window size in that mode's pixels (QVGA: SVGA mode,
    400 x 296 at 200, 148; VGA and SVGA: UXGA mode, 800 x 600 at 400, 300). The UXGA mode reads the whole array,
    so VGA and SVGA at 2x are expected to run at about half the frame rate.
  - OV3660 and OV5640: the same array window, with larger ISP offsets. The window stays binned only while the
    binned crop still has at least the output's pixels; otherwise it reads full resolution with the non-binned
    totals, which also lowers the frame rate (OV3660 VGA and SVGA, OV5640 SVGA).
  - Unknown sensors, and a camera that failed, answer SET_PARAM `CAM_ZOOM` 2 with `ERR_UNSUPPORTED`.
- **Protocol addition.** Parameter 41 `CAM_ZOOM` (1 or 2, live) and event 0x0010 `CAM_ZOOM`: arg0 the zoom in
  effect, arg1 the capture time of its first frame, arg2 0 OK, 1 unsupported, 2 sensor error. The blueprint says
  a new enum value needs a new protocol version; this stays in protocol 1 because an app without the code drops
  the event as a codec error and has no control that could ask for zoom. A new protocol version would be the
  stricter reading.
- **Why an event with a capture time.** Video frames have no spare byte, and the tracker must know the zoom of
  every frame to move its box. The event goes out with the first frame captured at the new zoom, then every 2 s
  for 10 s, and for every new session (three times in 4 s), because UDP can lose it. The app keeps a timeline of
  switches and looks up each frame by its capture time.
- **Planner.** Observations carry their zoom; the planner converts the box to full-field coordinates, which for a
  pinhole camera is exactly the same as using the zoomed field of view, so the gains and `hStar` keep their
  meaning and zoom tightens the framing without flying closer. The too-close edge rule uses the zoomed view,
  where a box gets cut off.
- **Tracker.** On a switch the tracked box is moved into the new view and the Vision request restarts from it with
  the same kind. Going to 2x loses the track when less than a quarter of the box stays in view.
- **Residual risks.** If every report of a switch back to 1x were lost, the app would take 1x frames as 2x and see
  the target smaller than it is, so assist would close in by up to a factor of two until the next report. The
  too-close height rule would then act too late; the edge rule, which works in the view, still applies. Gate 3
  should include a zoom switch under link loss.

## 6. Options I-22, I-9, and I-23

### 6.1 I-22 arming-disable reasons

- The split firmware reads Betaflight's arming-disable flags over MSP_STATUS_EX (command 150), carried in CRSF
  frames 0x7A (request) and 0x7B (reply) on the existing UART. It is read-only: no MSP write command exists in the
  code. Requests go out only while the flight controller reports disarmed, at most every 500 ms, right after an RC
  frame and only when the UART has room for the next RC frame. Replies are reassembled by
  `core/msp_codec`, which drops out-of-sequence chunks and anything longer than 64 bytes.
- `EVENT FC_ARM_REFUSED` now carries three arguments: `fc_mode_code` as before, the flags, and their count (0 and 0
  when no reply arrived within the last 2000 ms). The count tells the app which Betaflight table to use: 26 for 4.5,
  29 for 2025.12, 30 for 2026.6. The app shows "Flight controller refused to arm:" and the reasons in words, and
  leaves out ARM_SWITCH when anything else is set, since Betaflight sets it as a consequence of the others.
- Parameter 42 `FC_MSP_STATUS` (split only, live, default 1) turns the requests off. The `stats` line shows
  `fc_arm=<flags>/<count>`.
- Betaflight answers only when the build has `USE_MSP_OVER_TELEMETRY` (on for F4 targets with 1 MB of flash) and
  telemetry is on. Without it the app falls back to the mode code, as before.
- `crsf_fc_sim.py` answers MSP_STATUS_EX with flags that follow its state (RX_FAILSAFE, THROTTLE, ANGLE with
  `--refuse-arm`, ARM_SWITCH), `--arming-flag-count` picks the table, and `--no-msp` models a build without it.
  The mock drone's `arm_refused` scenario sends ANGLE and ARM_SWITCH.
- The app also shows the calibration failure sentences of 6.9 ("Keep the drone still" and the others), which it
  only logged before.

### 6.2 I-9 forward rangefinder (software side)

- Built with `-DTG_FEATURE_TOF=1` on the split target (`pio run -e split_fc_full` has it with every other split
  option); `tg_build.h` stops a single-target build that asks for it. The VL53L1X sits on I2C0 at GPIO2 and
  GPIO4; the camera's SCCB uses I2C1 with the same `i2c_master` driver, so they do not collide.
- `core/vl53l1x_uld` is a port of the parts of ST's Ultra Lite Driver that the stand-off needs, under ST's BSD
  3-clause option, with the register sequence host-tested against a fake sensor. The default configuration table
  was checked byte for byte against ST's source.
- `core/forward_standoff` turns readings into a level with hysteresis, and `CommandShaper` applies it before the
  joint tilt clamp, only in assisted flight (state `ASSISTED_TRACKING`, the planner, or gestures) and never in
  failsafe: HOLD and FAULT clamp pitch to 0 or more (no forward), BACK_OFF to +3° or more. Without a reading for
  250 ms the level is FAULT, so a dead or missing sensor never lets assist fly forward; a build with the option
  but no sensor fitted behaves that way from boot and tells the app.
- `EVENT STANDOFF` (0x0011): arg0 the level, arg1 the range in mm (-1 without one), on every change and for every
  new session. Capability bit 4 `TOF_FORWARD` is set once the sensor runs. Parameter 43 `TOF_STANDOFF` (split only,
  live, default 1) set to 0 disables the limit, and the level then reads 0. The HUD strip names the limit while it
  applies, and a banner shows while assist flies.
- `mock_drone.py --scenario standoff` reports the capability and walks the event through every level.
- Not done here, because it needs the part: weighing the module and its wiring (2.1 says about 1.0 g), checking the
  boot heap with the extra task (about 3 KB of stack plus the I2C driver), and the range checks of section 1.

### 6.3 I-23 camera clock

- I-23 needs no code: parameter 17 `CAM_XCLK_KHZ` already takes 10000, 16000, and 20000 and applies at the next
  boot. Gate 3 test 5 is where the value is chosen.

## 7. Option I-26: the bench-check web page

The drone serves one page at `http://192.168.4.1/` with video, battery, checks, and parameters, for bench work without
the iPhone app. Flying stays with the app.

- **No way to fly.** `web::kRoutes` in `core/bench_web.h` is the whole interface: the page, status, parameters, one
  camera frame, set a parameter, save. The server reaches the drone through four hooks, none of which leads to
  commands, setpoints, or motors. `tools/tests/test_bench_page.py` checks this against the source.
- **The flight link wins.** The server runs only in `CALIBRATING`, `DISARMED_SAFE`, and `EMERGENCY_DISARMED`, with no app
  heartbeat for 2000 ms and a degrade level below 3. Otherwise `tg_web` stops it and frees its sockets and memory, and
  it returns after 1000 ms of clear conditions. The check runs every 50 ms, and a browser that has stopped reading can
  delay the end of a request by its socket timeout of 1 s. TGLP, the sockets on 47800 and 47801, and the one-station
  limit of the access point are unchanged, so a laptop on the page and the phone cannot be connected together.
- **Parameters.** The `SET_PARAM` rules of 3.1.5 apply, and on top of them the page may write only in `DISARMED_SAFE` and
  `EMERGENCY_DISARMED`, also for live parameters. Saving goes through the same `SAVE_PARAMS` path in `tg_monitor`.
- **Other web sites cannot use it.** Requests must name the drone by IPv4 address, which stops DNS rebinding, and writes
  need the `X-TopGun-Bench` header, which another site cannot send. Anyone with the Wi-Fi passphrase can open the page,
  the same trust the app link has. It is plain HTTP inside WPA2.
- **Video** is one JPEG per request, so a slow link lowers the frame rate and adds no delay. `tg_video` copies a frame only
  while a browser is waiting for one; with the app connected the cost is one atomic load per frame.
- **Memory.** 96 KB of PSRAM for the frame, 4 KB of stack for `tg_web`, and about 5 KB of stack plus sockets for the server
  while it runs. The budget of 1.2.2 has no line for these.

- **Flash.** The page adds about 52 KB: split 0xf4a20, single 0xff720, split with every option 0x10ce00, at most 35 % of
  the application partition.

Run so far, without hardware: the rules in the host tests, the page in Chromium against the mock drone, and
`BenchWebServer` itself on ESP-IDF's Linux target with Chromium (page, video, set, save, refusals, and closing in about
100 ms, also with a client that had stopped reading). `Orchestrator`'s side has only been compiled. To check on the XIAO:

| Gate | Check |
| --- | --- |
| Gate 0 Part B | The page loads on an iPhone, an Android phone, and a laptop. With the page and its video open, `stats` shows at least 96 KB of free heap and a largest block of at least 32 KB. |
| Gate 0 Part B | Connecting the app closes the page (`bench page closed` on the console). After 20 rounds of opening the page and connecting the app, the free heap is back within 2 KB. |
| Gate 1 | Arming, with the app and with the controller hook if fitted, closes the page, and the RC frame interval stays inside its limits. |
| Gate 3 | Record the page's frame rate at each video size. The app's rate and latency are the same as with `TG_FEATURE_WEB=0`. |
