# Changelog

## 2026-08-07

- Converted the project from an active competition workspace to a documented
  post-competition archive after the user reported winning a provincial first
  prize. The award is explicitly labelled as user-reported pending an official
  certificate/result link.
- Added a current landing page, post-competition retrospective, reusable
  problem/solution handbook, version/evidence index, Codex task index,
  reproduction guide, public-release checklist and final-site information form.
- Updated the root Chinese navigation, project description, K230 navigation and
  STM32 README through K230-H08O/H08P and STM32-H22.
- Preserved the evidence boundary: H11 + H08O received very good user hardware
  feedback, while complete raw task timing and maximum-error records are absent;
  H22 is the last created candidate, not automatically the competition-final one.
- Extended `.gitignore` for nested Keil and Arduino build outputs. No candidate
  source, test record or local generated artifact was deleted.
- Did not stage, commit or push because the repository already contains unrelated
  uncommitted work and the H project still needs credential/license/size review.
- Added project-local `AI_START_HERE.md` and updated project instructions so the
  H folder remains understandable when shared without the rest of the workspace.
- Added the user's post-competition final-version confirmation: K230-H08O for
  vision and STM32-H20 for balance control. H22 remains a later-created candidate,
  and the line-following firmware is still unknown.

## 2026-07-31

- Read the related H-series task and confirmed its latest H08 result was H08D;
  this task later added H08E position display and H08F calibration collection.
- Preserved H08D as the hardware-tested same-frame detection baseline at about
  40.3-40.9 FPS and 20.6-20.7 ms inference.
- Reused the exact HYOLO11-03 YOLO11n weights without retraining and exported
  a fixed 1x3x96x320 ONNX model with output 1x5x630.
- Verified all 20 calibration images and all 70 old validation-video centre
  crops exceed confidence 0.40; these teacher-assisted data remain optimistic.
- Converted `K230-H-YOLO11-04` with nncase 2.9.0 to a 2,940,944-byte K230
  UInt8 KModel.
- Added H08G, which keeps H08D's packed-RGB same-frame LCD path while AI2D
  crops a 640x192 pipe ROI for the new 320x96 model. The user reports good
  real-hardware detection and nearly 57 FPS; continuous logs and long-run
  evidence still need archiving.
- Added H08H without modifying H08G: screen centre is 0 cm, configurable pipe
  endpoints are -12.5/+12.5 cm, integer-centimetre ruler ticks are drawn, and
  UART1 sends `$B,+03.42#`/`$B,-03.42#` or `$N#` at 115200 8N1.

## 2026-07-30

- Added the independent ESP32-H04 RTSP/RTP-MJPEG candidate after H03 showed a
  valid first JPEG followed by a 4.5-4.8 second HTTP send stall.
- Vendored MIT-licensed ESP32-RTSPServer 1.3.5 and corrected its RFC 2435
  payload handling, 4:2:0 type field, and AP-mode SDP address.
- Compiled, flashed, and boot-tested H04 on the real GC2145 ESP32-S3 module;
  RTSP playback and continuous-frame performance still require an Onvier test.
- Recorded H08C's successful same-frame visual test at about 21.6-22.0 FPS:
  CPU HWC-to-CHW copy about 22.9 ms, YOLO about 20.6 ms and display about
  1.5 ms.
- Added H08D using official AI2D `RGB_packed` to NCHW preprocessing, removing
  the measured 23 ms CPU copy while retaining the same packed frame for LCD
  composition. Hardware compatibility and recovered FPS remain unverified.
- Stopped H08B after the real LCD showed a corrupt magenta dot pattern. Normal
  overlay text over corrupt camera pixels isolated the failure to the
  RGBP888-to-packed-RGB display conversion; its detection logs are invalid as
  model evidence.
- Added H08C, which captures one packed RGB888 frame, explicitly copies HWC to
  CHW for YOLO, draws on the original same frame, and retains two display
  buffers to avoid zero-copy scanout lifetime corruption.
- Recorded H08's first K230 result: about 37.4-38.4 full-loop FPS and
  19.6-20.0 ms inference, with mostly strong detections plus transient zero/two
  detections.
- Reviewed the supplied 2.6-second phone video frame by frame and identified
  the visible moving-box lag as channel-0 background/channel-2 result timing,
  not the approximately 20 ms model inference alone.
- Added H08B to display the exact inference frame and its single
  highest-confidence detection as one synchronized RGB composition. This
  should mimic offline overlay alignment, at an unverified conversion/FPS cost.
- Added `K230-H08_pilot_yolo_lcd_fps.py`, a new-model detection-only candidate
  with local LCD boxes plus end-to-end FPS and mean YOLO inference-time display.
  It intentionally excludes RTSP, Wi-Fi, filters, UART and motor control, and
  waits for its first real K230 run.
- Inspected two Onvier recordings and found malformed high-frame-rate container
  timing plus repeated decoder warnings; preserved the originals and created
  stable 640x360/25 fps review copies.
- Recovered the 200 matching YOLO labels from the existing `data.zip` and
  standardized the output class name from `stell ball` to `steel_ball`.
- Built a source-safe pilot split: first video for training, second whole video
  for validation, with no random adjacent-frame leakage.
- Trained a static teacher and used it only to bootstrap video labels; removed
  29 unreliable or occluded frames after automated and visual review.
- Trained the 292-train/70-val YOLO11n 320 pilot candidate. It early-stopped at
  epoch 80, with its best checkpoint from epoch 55.
- Recorded host validation precision 0.9987, recall 1.0000, mAP50 0.9950 and
  mAP50-95 0.8731, with an explicit warning that teacher-generated validation
  labels make these metrics optimistic.
- Exported and host-checked a fixed 1x3x320x320 ONNX model, then converted it
  with nncase 2.9.0 to a 3,040,752-byte K230 UInt8 KModel.
- Added preserved candidate `K230-H-YOLO11-03_pilot_video_20260730`; K230
  loading, detection accuracy, FPS and RTSP coexistence remain untested.

## 2026-07-29

- Created the 2026 H-problem project area.
- Extracted requirement 1 and selected direct AP + H.264 RTSP architecture.
- Recorded the open-source adoption decision.
- Verified the imported MIT snapshot checksums and host syntax; documented why
  its scripts are not copied unchanged.
- Added `K230-H01_rtsp_tablet_demo.py`.
- Passed host-side `compile()`; hardware and CanMV runtime remain unverified.
- Fixed CanMV V1.8 compatibility: removed unsupported
  `sys.print_exception()`, preserved the original traceback by re-raising, and
  stopped calling unsupported `WLAN.active(False)` during AP cleanup.
- Recorded the observed AP IP `192.168.169.1`.
- Adapted all VENC lifecycle calls to the CanMV V1.8/v0.6 auto-allocated
  channel API after the hardware reported the `SetOutBufs` signature mismatch.
- Replaced optional physical-address RTSP sending with the documented byte
  sending path after the tablet stayed black, and added five-second VENC
  packet/byte health reports.
- Recorded four consecutive healthy byte-send windows from real hardware;
  tablet/player compatibility remains unresolved.
- Confirmed Xiaomi Pad 8 Pro obtained `192.168.169.2/24` with gateway
  `192.168.169.1`.
- Added a short-address compatibility preset: RTSP port 554/session `a`,
  H.264 Baseline, 640x360 at 25 fps and 1000 kbit/s.
- Verified live video display on a Xiaomi Pad 8 Pro using VLC at
  `rtsp://192.168.169.1/a`; the remaining issue is subjectively high latency.
- Rejected Android screen recording as the formal workflow and selected
  receiver-side direct RTSP-to-MP4 recording for the next tablet test.
- Recorded successful low-latency display and direct recording in Onvier Free
  22.05 on Android 16.
- Added separate unverified K230-H02 at 960x540, 25 fps, 1600 kbit/s and GOP
  10 as a stability-first compromise while preserving K230-H01 unchanged.
- Recorded that the briefly proposed 1280x720 H02 preset was rejected before
  hardware testing; future recognition will use a separate low-resolution
  sensor channel instead of processing the tablet display stream.
- Accepted K230-H01 direct AP + RTSP + Onvier as the usable initial
  hardware-tested video baseline; deferred further resolution tuning.
- Added `docs/H题_总体结构与控制路线_v0.md` with the one-DOF servo-pushrod
  mechanism, split K230/STM32 control architecture, staged PD-first tuning,
  separate vehicle speed modes, and integration gates.
- Reviewed the new 200-image YOLO dataset read-only and recorded its
  small-object, center-bias, missing-negative, and installed-scene gaps.
- Archived the supplied `11023.tar` model package unchanged as
  `K230-H-YOLO11-01`; recorded the user-reported approximately 30 FPS result,
  model hash, 320x320 input, and generated demo parameters.
- Changed the planned rod actuator from a digital servo to a stepper crank and
  pushrod, adding homing, limits, lost-step, acceleration, and feedback
  requirements.
- Identified that the generated YOLO11 video demo returns boxes in 800x480
  display coordinates even though its RGB input is 640x360.
- Added host-syntax-checked K230-H03 combining the verified byte-mode RTSP path
  and YOLO11 inference on separate sensor channels.
- Added one-second benchmark output for raw/filtered center offset, confidence,
  detection age, AI FPS, snapshot/inference/GC time, RTSP FPS, and bitrate.
- Optimized H03 by omitting display and stream overlay, removing per-frame
  logging, reducing GC frequency, and moving RTSP sending to a background
  thread; all performance claims remain pending real hardware logs.
- Recorded H03's first `ENOENT` run as a missing SD-card model, added automatic
  search of three common model paths, and replaced the bare file check with
  explicit upload guidance.
- Corrected H03's primary model path to the actual SD-card location
  `/sdcard/stellball/yolo11n_det_320.kmodel`.
- Recorded H03's first real combined YOLO/RTSP run: approximately 38-43 AI FPS,
  20-22 ms inference, live Onvier playback, and high-confidence center-offset
  reports; no overlay was expected in this performance candidate.
- Added host-syntax-checked K230-H04 with a three-channel ST7701 local LCD
  overlay for the detection box, center line, offset, and confidence while
  retaining raw RTSP.
