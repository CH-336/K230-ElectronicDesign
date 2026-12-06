# Tasks

Updated: 2026-08-07.

## P0 — Post-competition archive

- [x] Record the 2026-08-07 user-reported provincial first-prize outcome with
  an explicit evidence boundary.
- [x] Create a current project landing page and update root navigation.
- [x] Summarize the technical route, encountered problems and reusable solutions.
- [x] Index K230 H01-H09 and STM32 H01-H22 without overwriting candidates.
- [x] Index the related Codex tasks by stable task ID and topic.
- [x] Add reproduction, staged testing and public-release guidance.
- [x] Extend `.gitignore` for Keil/Arduino generated directories without deleting
  local artifacts.
- [x] Confirm competition-final K230-H08O and balance STM32-H20 by user report.
- [ ] Confirm the competition-final line-following firmware version.
- [ ] Add official result/certificate or competition result link if the team wants
  it public.
- [ ] Add formal per-task timing and maximum-error evidence if it still exists.
- [ ] Rotate/redact the historical plaintext hotspot credentials before any public
  push.
- [ ] Review repository size, licenses and personal data, then stage/commit only
  after the owner approves the publication set.

The remaining development-time checklist below is retained as historical state.
Unchecked items do not mean the competition result is invalid; they mean the
corresponding raw evidence was not archived in this workspace.

## P0 — Requirement 1 Bring-Up

- [x] Read and extract H-problem requirement 1.
- [x] Review the 2026-07-28 open-source snapshot for relevance.
- [x] Select direct K230 AP + H.264 RTSP + tablet recording architecture.
- [x] Pass host-side syntax compilation for K230-H01.
- [ ] Record exact K230 board, camera, and Wi-Fi module.
- [x] Record CanMV `V1.8-2-gdb23dc4` and firmware `0.4.0`.
- [x] Verify K230 AP creation and record its IP as `192.168.169.1`.
- [x] Verify Xiaomi Pad 8 Pro receives `192.168.169.2/24` with gateway
  `192.168.169.1`.
- [x] Verify continuous byte-mode H.264 output for at least 20 seconds.
- [x] Identify that the previous tablet test used a browser without native
  RTSP playback.
- [x] Install and test VLC on the Xiaomi Pad 8 Pro.
- [x] Verify `rtsp://192.168.169.1/a` opens and displays live video.
- [x] Install Onvier and verify generic RTSP display plus direct recording.
- [x] Record the direct AP + RTSP + Onvier workflow as the usable initial
  hardware-tested baseline.
- [ ] Verify the complete Onvier recording is saved and can be replayed from
  start to finish; do not use Android screen recording as the formal workflow.
- [ ] Deferred: run K230-H02 at 960x540/25 fps/1600 kbit/s and compare sharpness,
  latency, stability, temperature, recording, and playback against K230-H01.
- [ ] Cold-power H02 after the new 3000 ms settle wait; verify the hotspot
  appears without an IDE run before using H02 to record dataset videos.
- [ ] Reduce VLC network caching and measure the resulting glass-to-glass delay.
- [ ] If player tuning is insufficient, create a separate low-latency K230
  preset without overwriting the current hardware-tested configuration.
- [ ] Mount the camera rigidly and frame the full 25 cm rod plus both end limits.
- [ ] Record a continuous 5-minute rolling-ball video without disconnects.
- [ ] Stop recording, verify the file exists, and replay the complete video.
- [ ] Measure approximate glass-to-glass latency and record the result.
- [ ] Repeat with chassis motors running to check power and RF interference.

## P1 — Robustness

- [ ] Perform three cold boots without changing tablet settings.
- [ ] Perform a 30-minute continuous stream test.
- [ ] Verify reconnection after the tablet leaves and rejoins the access point.
- [ ] Check image clarity under competition lighting.
- [ ] Add a backup receiver/player and rehearse file export.

## Later, Separate Candidates

- [ ] Record the exact stepper motor, driver, supply, microstep setting, crank
  radius, linkage geometry, homing switch, and any position feedback.
- [ ] Build a one-DOF rod mock-up with a transverse pivot, stepper motor, short
  crank, adjustable pushrod, ball joints, homing switch, and mechanical limits.
- [ ] Manually test rod commands at approximately +/-1, +/-2, and +/-3 degrees
  before enabling any visual closed loop.
- [ ] Recollect installed-camera data across the full rod, multiple tilt angles,
  motion blur, vibration, lighting changes, and empty-pipe hard negatives.
- [ ] Split YOLO train/validation sets by capture session rather than adjacent
  frames, and rename class `stell ball` to `steel_ball`.
- [x] Deploy an isolated local YOLO training environment on the RTX 4060:
  Python 3.11, CUDA PyTorch 2.11, Ultralytics 8.4.96 and FFmpeg 8.1.2; CUDA
  matrix and YOLO11n 320 single-image inference smoke tests passed.
- [x] Create the `training/steel_ball_video/` recording manifest, whole-video
  split-aware frame extractor, prelabel helper and YOLO11n training entry.
- [x] Complete a limited pre-vehicle pilot: keep the two supplied recordings
  in separate source splits, curate 292 train/70 val images, train YOLO11n 320,
  export fixed-shape ONNX, and convert a new UInt8 KModel candidate.
- [ ] Load `K230-H-YOLO11-03` from an independent SD-card path on real K230;
  verify model initialization, steel-ball detection, false positives, AI FPS,
  RTSP coexistence and thermal stability without overwriting the old model.
- [x] Create H08 as the isolated new-model camera/LCD/FPS smoke-test candidate.
- [x] Run H08 on K230: observed about 37.4-38.4 FPS and 19.6-20.0 ms inference
  with mostly high-confidence detections; moving LCD overlay still trails the
  independently refreshed background video.
- [x] Run and stop H08B after its first K230 run displayed corrupt magenta
  planar-RGB data; do not use its mostly `NOT_FOUND` output to assess the model.
- [x] Run H08C: image and same-frame tracking are good, but the approximately
  22.9 ms CPU HWC-to-CHW copy limits the complete loop to about 21.6-22.0 FPS.
- [x] Run H08D and verify AI2D accepts packed RGB input; the user reports
  correct image/detection and stable same-frame moving-box alignment.
- [ ] Run a longer H08D thermal/memory test and retain 20 consecutive FPS,
  inference and display-time log lines.
- [x] Test H09 and stop it as a control candidate: fresh coordinates fell from
  about 38 to 19.7/9.0/0 during loss, with cross-to-axis artifacts and
  asynchronous-display trailing.
- [ ] Run H08E at centre and known +/-2.3 cm positions; verify sign, monotonicity,
  no stale cross on loss, same-frame alignment and the provisional CAL1 scale.
- [x] Create H08F to collect median same-frame YOLO centres using the LCKFB
  GPIO53 board key; revise its impractical 11-mark default to left contact,
  physical centre and right contact using the 25 cm pipe and 1.0 cm ball.
- [ ] Lock the final camera/pipe pose, run all three H08F points, and retain the full
  `CALIBRATION_POINTS` table plus each point's x/y spread.
- [ ] Build the runtime piecewise-interpolation candidate only after the H08F
  table is captured; do not reuse CAL1 as a full-travel scale.
- [x] Reuse the HYOLO11-03 weights to export and host-check a fixed 320x96
  rectangular ONNX; all 20 calibration and 70 old validation centre crops
  exceeded confidence 0.40.
- [x] Convert K230-H-YOLO11-04 with nncase 2.9.0 to a 2,940,944-byte UInt8
  KModel without overwriting the 320x320 baseline.
- [x] Create H08G with H08D's same-frame packed-RGB display plus a configurable
  640x192 AI2D crop feeding the 320x96 KModel.
- [x] Upload the ROI KModel as `/sdcard/steel_ball_roi_320x96.kmodel` and run
  H08G: user reports good recognition and nearly 57 FPS. The raw 20-line
  FPS/inference/display log still needs to be archived.
- [ ] Verify H08G's green ROI contains the whole ball path, then compare moving
  accuracy, false positives and long-run stability directly against H08D.
- [x] Create H08H from H08G with screen-centre zero, configurable
  `-12.5/0/+12.5 cm` endpoint mapping, 1 cm ruler ticks and UART1 ASCII output.
- [ ] Align the real pipe endpoints to H08H's markers (or update their pixels),
  then verify centre, left/right sign and endpoint monotonicity.
- [ ] Connect K230 IO3 TX and GND to the STM32F103VET6 receiver, verify
  `$B,+dd.dd#`, `$B,-dd.dd#`, `$N#` and the STM32 100 ms stale-data timeout
  before enabling any motor motion.
- [x] Create independent H08I from H08H using side UART2 on K230 IO11 TX and
  IO12 RX; preserve the V1 frames and left-negative/right-positive coordinates.
- [ ] Connect K230 H08I IO11 TX and GND to the STM32 receiver, verify valid,
  lost-target and 100 ms stale-data handling with the motor disarmed.
- [x] Confirm H08I side UART2 reaches STM32 UART5 and updates the OLED with
  ball position data.
- [x] Preserve H08I and create H08J with the user-reported
  `-10/-5/0/+5/+10 cm` correction table shared by display, UART output and
  ruler ticks; retain the photographed `+/-12.5 cm` endpoint pixels.
- [x] Stop H08J before hardware validation after the denser left-side data
  superseded its approximate five-point table; retain it as an early draft.
- [x] Preserve H08J and create H08K from the denser eight-point left-side
  measurements; keep `0…+12.5 cm` exactly unchanged and retain endpoint pixels
  `20/320/620`.
- [x] Stop H08J/H08K without deleting them after the pipe was found skewed and
  new `-7.50 -> -7.68` / `-4.10 -> -4.46 cm` readings contradicted the earlier
  left-side trend; restore unchanged H08I as the recommended K230 program.
- [ ] Mechanically lock the pipe and camera, align centre and both ends, then
  collect a fresh COM7 calibration dataset without moving either structure.
- [x] Preserve H08I and create H08L using `D=23.2 cm` and left effective depth
  angle `4.58 degrees`; keep the complete right half exactly unchanged.
- [ ] Run H08L with K1 unpressed and capture stationary COM7 medians at
  `-10/-7.45/-4.10/0/+5/+10 cm`; do not adopt it unless left error is stable
  within about `0.15 cm` and the right side remains unchanged.
- [x] Enable H08L's official ST7701-to-CanMV-IDE mirror without changing
  detection, geometry or UART values.
- [ ] Run mirrored H08L with K1 unpressed and compare K230 sequence/FPS against
  the prior approximately 57.1 FPS baseline before using the mirror for tuning.
- [x] Capture the first unarmed H08L baseline: 150/150 valid frames, exact
  10.00 Hz telemetry, zero drops, no armed frames, `K1:READY`, +0.21 cm,
  U=0, Emm +0.05 degrees and inferred 56.51 fresh K230 measurements/s.
- [ ] Reload and run the tagged `H08L-I1` file in CanMV IDE; do not call IDE
  mirroring verified until the captured computer screen shows its image.
- [x] Detect the connected ST-LINK (`VID_0483&PID_3748`) and locate Keil at
  `D:\keil5\UV4\UV4.exe`; note that the H10T project still has its previous
  UL2/CMSIS-DAP selection.
- [ ] Select and verify ST-LINK against the STM32F103VE before the first direct
  AI-tuned firmware flash; never flash through an unverified project driver.
- [x] Create STM32-H03 from H02 with persistent K1 arm diagnostics and
  conservative manual-PD test parameters; preserve H01/H02.
- [ ] Burn H03 and record the OLED third-line text before and after releasing
  K1; do not place the ball near an end or run the full +/-5 cm task.
- [x] Explain the photographed H03 `NO:X`: measured `+3.54 cm` exceeds its
  center-start gate while the motor link is already `READY`.
- [x] Create host-built STM32-H04 for automatic
  `center -> +5 cm -> -5 cm -> hold`, with position/speed transition windows,
  frozen completion time, 5 s timeout and retained safety stops.
- [ ] Burn H04, place the stationary ball at zero, confirm `K1:READY`, then
  verify only the initial `GO:+5` direction with a hand on K3 before allowing
  the complete sequence.
- [x] Diagnose the H04 `MTR:TRK` photo: the motor reached `A=+2.6°`, so the
  signed tracking comparison—not lack of motion—caused the lock.
- [x] Create STM32-H05 without the uncalibrated tracking lock; keep running
  after 5 s with `LATE:*`, while retaining emergency, vision, edge,
  communication and near-mechanical-angle stops.
- [ ] Burn H05 and capture one continuous run showing `GO:+5`, `GO:-5` or
  `LATE:*`, actual ball direction, maximum U/A and final S.
- [x] Recalculate the mechanism scale from the measured 2.3 cm crank and
  23.6 cm rod arm; record that 3 motor degrees is only about 0.29 rod degrees.
- [x] Create STM32-H06 with motor-domain Kp/Kd scaled for approximately
  15-degree initial drive, 22-degree command limit, and +5-window-gated
  transition to -5.
- [x] Run H06 far enough to observe a comparatively accurate +5 cm stop and
  excessive leftward speed after crossing the center; this is only partial
  evidence and does not pass the complete third task.
- [x] Create STM32-H07 preserving the +5 cm leg while adding a lower-drive
  left-half phase and an early -2.0 cm brake phase with asymmetric
  drive/return slew limits.
- [x] Test H07: it avoided the immediate left-end throw but stopped at about
  -4 cm and did not enter the -5 +/-0.6 cm completion window.
- [x] Create STM32-H08 using actual K230 frame intervals to estimate velocity
  and acceleration, a `sqrt(2*a*d)` remaining-distance speed profile, and a
  rolling-ball/mechanism model to calculate motor angle.
- [ ] Burn H08 and retain one continuous video showing OLED `X/T/V/R/G/U`,
  maximum overshoot at both targets, and whether `DONE:-5` occurs within 5 s.
- [x] Preserve H10 and create host-built STM32-H10T with TX-only UART4/PC10
  telemetry at approximately 10 Hz; retain identical H10 control constants.
- [x] Burn H10T, diagnose the initial all-baud zero-byte result as reversed
  DL-20 RX/TX wiring, then verify 150 valid frames in 15 seconds at exactly
  10.00 Hz with `tx_drop_count=0`.
- [x] Record the isolated H10T frame state as `flags=0x18`, `k230_seq=0`,
  `NO:VISION`: Emm linked/enabled, but K230 vision was not active.
- [x] Preserve the host-built USART2 experiment as stopped H10T2; do not flash
  it because corrected wiring proved the original UART4 H10T path works.
- [x] Start K230-H08I with H10T and K1 unpressed; record 299 parsed samples in
  30 seconds, exact 10.00 Hz telemetry, zero drops, `flags=0x1B`, and K230
  sequence growth corresponding to about 57.1 fresh frames/s.
- [ ] Place the ball stationary near 0 cm, retain a 10-second unarmed baseline,
  and verify `K1:READY` before the first H10T centre-hold attempt.
- [ ] Record and upload all enabled train/val/test sessions listed in
  `training/steel_ball_video/manifests/recording_manifest.csv`.
- [ ] Extract frames, generate automatic prelabels, manually review every
  label and retain empty-pipe hard negatives before formal training.
- [ ] Train the primary YOLO11n 320 model locally and archive metrics,
  `best.pt`, ONNX conversion evidence and a held-out test result.
- [ ] After the YOLO11 baseline is verified, train YOLO26n on the identical
  split for an A/B comparison; do not adopt it before K230 conversion and
  hardware FPS/accuracy tests pass.
- [ ] Create a steel-ball position-detection candidate.
- [x] Build K230-H03 from K230-H-YOLO11-01 to output one selected detection's
  timestamped center offset, confidence, and lost-target state without motor
  control.
- [ ] Copy `yolo11n_det_320.kmodel` to `/sdcard/`, run K230-H03, and capture at
  least 20 consecutive one-second performance lines.
- [ ] Verify Onvier continues to display/record H03 at
  `rtsp://192.168.169.1/a` while YOLO is active.
- [x] Verify Onvier continues to display H03 while YOLO is active.
- [ ] Place the ball at center, approximately +/-5 cm, and near both ends;
  verify offset sign, monotonicity, confidence, lost-target state, and FPS.
- [ ] Measure the fixed camera's actual pipe left/right endpoint pixels and set
  `PIPE_CENTER_X` plus `PIXELS_PER_CM`.
- [x] Run H04 and verify the ST7701 local screen shows the detection box,
  center line, filtered offset, and confidence while RTSP remains live.
- [x] Compare H04 AI/RTSP FPS against the hardware-observed H03 baseline:
  H04 measured approximately 34-36 AI FPS and 40-47 RTSP FPS; local OSD costs
  a small amount of AI throughput but remains suitable for visual debugging.
- [x] Run H05 and verify that Onvier displays the detection box, center line,
  and filtered pixel offset at `rtsp://192.168.169.1/a`. Initial result: AI
  remains about 37 FPS, but WriteBack RTSP is about 17-21 FPS with occasional
  dropped frames; keep it as a display/recording candidate, not a control path.
- [ ] Run H06 against H04 with a fast rolling ball; compare perceived box lag,
  `raw`/`filt`/`pred` offsets, velocity plausibility, lost-target behavior, and
  AI/RTSP FPS before selecting any filter parameters for later control.
- [ ] Compare H06B against H06 during rest, acceleration, steady fast motion,
  deceleration, and reversal; verify that reduced lag does not create static
  jitter or reversal overshoot, and save 10-20 `raw/filt/pred/v` log lines.
- [x] Archive the failed pure-LAB H07 as `K230-H07A_pure_lab_failed.py`.
- [ ] Run the revised H07 YOLO-guided LAB ROI tracker; verify source switching,
  fresh measurement rate, false positives, loss/re-acquisition, and moving-ball
  accuracy before adopting any claimed FPS improvement.
- [ ] Give steel-ball recognition its own low-resolution sensor channel instead
  of processing the tablet display stream.
- [ ] Add endpoint-referenced pixel-to-centimeter calibration and filtered ball
  velocity estimation.
- [ ] Implement stationary limited-angle PD control before adding integral gain.
- [ ] Implement acceleration-limited step-pulse generation on STM32; never turn
  per-frame YOLO jitter directly into pulse bursts.
- [ ] Develop the IR line-following and wheel-speed loops independently from
  the ball loop.
- [ ] Integrate at 0.22-0.24 m/s with acceleration ramps before attempting the
  separate <=20 s fast-lap mode.
- [ ] Calibrate pixels to the 0.1 cm scale marks.
- [ ] Create UART output and control integration only after visual measurement is stable.

## ESP32-S3 Image-Only Side Experiment

- [x] Preserve H01-H03 and create independent H04 RTSP/RTP-MJPEG candidate.
- [x] Compile, flash, and boot H04 on the real GC2145 ESP32-S3 module.
- [ ] Open `rtsp://192.168.5.1/a` in Onvier using RTP/UDP and verify that
  moving video continues beyond the first frame.
- [ ] Retain at least six consecutive five-second H04 serial statistic windows.
- [ ] Compare H04 frame rate, latency, clarity, and stutter against H01 and H03.
- [ ] Record in Onvier, stop cleanly, and replay the complete file.
- [ ] Run a ten-minute H04 stream before calling it stable.
