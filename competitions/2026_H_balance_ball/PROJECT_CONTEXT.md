# Project Context

> Post-competition archive entry (2026-08-07): `README.md` and
> `docs/赛后总复盘_20260807.md`. The user reported a provincial first prize after
> the competition. Record this as user-reported outcome until an official result
> or certificate is linked.
>
> Frozen references: K230-H08O, STM32-H11 and the H10T1J + H08O task-4/5 pair.
> H11/H08O received very good user hardware feedback, but the handoff does not
> contain complete raw timing and maximum-error evidence. H12-H22 are the later
> task-6 development chain. The user confirmed competition-final vision H08O and
> balance controller H20 on 2026-08-07; the line-following version remains pending.

> Latest AI handoff for task-3 simulation tuning and the H11 candidate:
> `AI_MEMORY_20260801_H11_SIM_TUNING.md`. Read it before continuing H09/H10/H11
> control work; the older context below mainly documents the requirement-1 RTSP phase.
>
> Portable tutorial for tuning a different but mechanically similar car:
> `AI_TUTORIAL_TUNE_ANOTHER_SIMILAR_CAR.md`. It teaches the workflow and explicitly
> forbids copying this car's calibrated parameters.
>
> Compact handoff from the preserved task-3 result to a new task-6 discussion:
> `AI_HANDOFF_20260801_TASK3_TO_TASK6.md`. Read this first in the task-6 thread.

Updated: 2026-08-07. The historical context below intentionally preserves the
development-time facts and open items; use the post-competition documents for
the current navigation and evidence wording.

## Objective

Build and document the 2026 H-problem car-mounted balance-ball system. The
competition implementation is complete and the repository is now a long-term
technical archive. The historical first isolated milestone was requirement 1:
stable live video of the complete 25 cm grooved rod on a tablet, with a saved
recording and successful playback.

## Minimum Scoring Goal

Complete requirement 1 before integrating ball detection or control:

- camera/transmitter fixed on the vehicle;
- complete rod and steel-ball motion visible;
- receiver/display/storage equipment outside the track;
- stable real-time display;
- complete recording of every test;
- playback on request.

## Current Candidate

`k230/current/K230-H01_rtsp_tablet_demo.py`

K230-H01 creates a local 2.4 GHz access point and streams a 640x360 H.264
RTSP session. The tablet connects directly to the K230 access point. Recording
is intentionally performed on the tablet so a K230 SD-card write failure cannot
silently remove the judging video.

## Source Adoption

The implementation is adapted from the read-only CanMV official RTSP server,
WLAN AP, and video-encoder examples already stored in this repository.

The MIT-licensed `JiahaoLiu2005/2025_E_Challenge` snapshot imported on
2026-07-28 was reviewed. Its camera initialization and data-collection patterns
remain useful for later vision work, but its rectangle/color algorithms and
UART frames are unrelated to H requirement 1 and are not copied into K230-H01.

## Current Verified State

Host-side `compile()` completed successfully on 2026-07-29. The referenced
WLAN, encoder, and RTSP API shapes were found in the local read-only CanMV
sources. This does not prove CanMV firmware compatibility.

The user ran K230-H01 on CanMV `V1.8-2-gdb23dc4` with firmware `0.4.0`.
AP creation succeeded and returned `192.168.169.1`. The first RTSP bring-up
failed, but the original exception was hidden by an incompatible
`sys.print_exception()` call. The diagnostic path is now fixed so the next run
exposed an encoder API mismatch. The installed firmware uses the newer
auto-allocated VENC channel API documented for CanMV v0.6:
`SetOutBufs(buf_num, width, height)`, `Create(attributes)`, and no explicit
channel argument for stream lifecycle methods. K230-H01 has been adapted to
that API and remains `CANDIDATE`.

The next run reached RTSP startup, but the tablet remained black and loading.
The log showed that K230-H01 had selected the optional physical-address send
path. The current v0.6 RTSP example uses `rtspserver_sendvideodata()` with
copied bytes, so K230-H01 now forces that documented path and reports encoded
packet/byte totals every five seconds.

The byte-send run then produced four consecutive healthy five-second windows:
295-296 packets and 2,923,161-3,004,357 bytes per window. This confirms that
the camera, H.264 encoder, and K230 RTSP send loop are continuously active.
Tablet display and playback are still unverified; the remaining fault domain is
the tablet network path, RTSP player, transport mode, or decoder compatibility.

The Xiaomi Pad 8 Pro was confirmed at `192.168.169.2/24` with gateway
`192.168.169.1`, excellent signal, and a 72 Mbps link, so AP association and IP
configuration are correct. K230-H01 now uses a compatibility preset: standard
RTSP port 554, session `a`, H.264 Baseline, 640x360, 25 fps, and 1000 kbit/s.
The resulting short URL is `rtsp://192.168.169.1/a`.

The Xiaomi Pad 8 Pro has now opened `rtsp://192.168.169.1/a` successfully in
VLC, while the K230 continued reporting live VENC packet output. This confirms
the AP, RTSP server, H.264 encoder, and tablet display path on real hardware.
The remaining issue is subjectively high end-to-end display latency; tablet
screen recording and scored-test operation are still unverified.

Onvier Free 22.05 then displayed the same stream with lower subjective latency
and successfully recorded it. Its Android 16 log confirmed the tablet address
as `192.168.169.2` and showed Qualcomm H.264 hardware-decoder use. The remaining
image-quality issue is that the 640x360 source becomes visibly soft when
expanded across the 11.5-inch tablet. K230-H02 is therefore a separate,
unverified 960x540, 25 fps, 1600 kbit/s candidate with GOP 10. The briefly
proposed 1280x720 setting was rejected before hardware testing because it did
not adequately account for later vision workload and stability margin.
K230-H01 is preserved as the hardware-tested fallback. Future recognition
should use an independent low-resolution sensor channel rather than processing
the tablet display stream.

The user accepted the direct-AP, H.264 RTSP, and Onvier workflow as usable
after this initial hardware test. K230-H01 remains the current baseline despite
its soft full-screen image. No further resolution change is required now, and
K230-H02 remains untested and deferred. This is an initial-use result, not a
claim of long-duration or competition-ready stability.

The full H-problem requirements were then re-read for system planning. The
recommended baseline is a one-DOF longitudinal rod with a transverse left-end
pivot. The user selected a stepper motor with a short crank and pushrod at the
right end; this requires homing, mechanical limits, acceleration-limited pulse
generation, and preferably closed-loop position feedback. K230 will provide
video and timestamped ball measurements; STM32 will own hard-real-time rod,
vehicle, safety, and task-state control. Initial ball control will be
position-plus-velocity feedback with limited rod angle, not an immediate full
PID. The detailed staged plan is in
`docs/H题_总体结构与控制路线_v0.md`.

The newly created `<PROMPT_ROOT>\data.zip` was reviewed read-only. It
contains 200 labeled 640x480 images with one small ball box per image. It is
adequate for an initial detector proof but is center-heavy and lacks empty-pipe,
installed-camera, motion-blur, vibration, lighting, and motor-running examples.
The class label is currently misspelled `stell ball`.

The user supplied `11023.tar`, containing a 320x320 YOLO11n KModel, generated
camera/picture demos, and a validation image. The user reports approximately
30 FPS real-camera detection. The unchanged package is archived under
`k230/models/K230-H-YOLO11-01/`; simultaneous RTSP, installed-camera accuracy,
moving-ball accuracy, and closed-loop suitability remain unverified.

The generated demo uses a 640x360 RGB input but an 800x480 display. The local
official YOLO11 video-mode postprocessor returns `[x, y, width, height]` boxes
in display coordinates, so the current horizontal center is 400, not 320.
The next vision candidate must unify the coordinate system and output filtered,
timestamped ball offset rather than direct motor pulses.

K230-H03 now combines the hardware-tested H01 RTSP architecture with the
supplied YOLO11 model. It uses sensor channel 0 for 640x360 YUV hardware
encoding and channel 2 for 640x360 RGB inference. The YOLO display/result
coordinate size is deliberately also 640x360, so the default pipe center is
`x=320`. H03 reports raw and filtered pixel offset, confidence, target age,
AI FPS, snapshot time, inference time, GC time, RTSP FPS, and RTSP bitrate.

To preserve performance and the verified decoder path, H03 sends the raw video
without boxes, runs byte-mode RTSP in a background thread, does not initialize
LCD/HDMI, avoids per-frame printing, and performs GC every 30 frames. It passed
host-side syntax compilation only; thread behavior, simultaneous RTSP and NPU
operation, FPS, tablet playback, and coordinate correctness require real K230
testing.

The model is currently stored on the K230 SD card at
`/sdcard/stellball/yolo11n_det_320.kmodel`; H03 uses this as its primary path
and retains fallback search paths for later file organization changes.

H03 subsequently completed an initial real K230 run after the model path was
corrected. Onvier RTSP remained live while YOLO reported approximately 38-43
FPS, 20-22 ms inference, and 43-53 RTSP frames/s. Serial results contained
high-confidence center offsets, confirming detection; intermittent lost-target
and low-confidence large-offset cases remain expected training/filtering work.
H03 deliberately contains no LCD or RTSP overlay. H04 subsequently completed
an initial real K230 run: the ST7701 LCD overlay and concurrent raw RTSP both
remained active, while YOLO measured approximately 34-36 FPS with about
20-22 ms inference and high-confidence detections. H04 leaves RTSP raw by
design, so the tablet does not show pixel offset. H05 is the separate,
Display WriteBack candidate that re-encodes the final LCD composition so the
tablet can show the box, center line, and offset. H05 completed an initial
real K230 test with tablet overlay and a short recorded MP4: AI stayed near
37 FPS and 19-21 ms inference, while the WriteBack RTSP path reached only
about 17-21 FPS with occasional dropped WriteBack frames. It remains a
demonstration/recording candidate rather than a control-image path.

H06 is a hardware-tested H04 derivative. It runs a 2-D
constant-velocity Kalman filter only for local-display annotation, predicting
the box and offset to the current display time plus an initially hardware-tuned
35 ms while retaining the raw RTSP path. A 3000 ms startup settle delay fixed
the initial power-bank offline boot failure; local display and AP then started
without an IDE run. It does not issue motor commands.

The user then found that increasing `OVERLAY_PREDICTION_LEAD_MS` does not keep
improving fast-motion tracking; a 30 ms autosave was more natural, while some
lag remained during acceleration. H06 is preserved unchanged as the tested
baseline. H06B is a not-yet-hardware-tested derivative that uses the 30 ms
lead, a more responsive process model, speed-dependent anchoring toward the
latest YOLO centre, and reversal damping. It is intended to distinguish filter
lag from actual exposure motion blur.

The first pure-LAB H07 failed to detect the reflective steel ball in the real
pipe scene and is archived as `K230-H07A_pure_lab_failed.py`. The revised H07
is a not-yet-hardware-tested hybrid: trusted YOLO boxes automatically update a
LAB threshold, while LAB tracks only inside a local ROI between periodic YOLO
re-acquisitions. The first hybrid hardware run detected the ball, but its box
jumped between LAB fragments and periodic YOLO corrections. H07 now keeps the
latest YOLO box size, smooths LAB centres, gates aspect/area/45 px jumps, and
smooths YOLO correction; this anti-jump revision still requires hardware
retest. The current GC2093 reports a 60 FPS sensor output, so an 80-90 FPS
tracker claim must still be validated as fresh optical measurements rather
than loop rate.

A separate video-dataset and local-training workflow now exists under
`training/steel_ball_video/`; it does not replace H01-H07. The user's RTX 4060
Laptop GPU was detected with 8 GB VRAM. An isolated Python 3.11 environment at
`<VENV_PATH>` now contains PyTorch 2.11.0+cu128,
torchvision 0.26.0+cu128 and Ultralytics 8.4.96. CUDA matrix execution and an
official YOLO11n 320 GPU inference both passed. FFmpeg 8.1.2 is installed for
video frame extraction. No formal video dataset has yet been received,
annotated or trained.

YOLO11n remains the primary model because its KModel, CanMV YOLO11
postprocessor, H03-H07 integration and real K230 performance already have
evidence. The locally archived CanMV sources also contain YOLO26 detection
classes and examples, but YOLO26 has not yet completed this project's ONNX to
KModel conversion, K230 smoke test or H-series integration. YOLO26n is
therefore reserved for a later same-dataset A/B experiment rather than
replacing the proven YOLO11 path immediately.

The first attempt to use H02 as an offline-powered 960x540 recording source did
not create its Wi-Fi hotspot. H02 now applies the same interruptible 3000 ms
boot-settle wait that previously fixed H06 offline startup. This H02 change is
host-syntax-tested only until the user repeats a cold-power hotspot test.

While the 3D-printed vehicle structure is pending, two Onvier recordings and
the earlier 200-image static dataset were used for a deliberately limited pilot
training run. The malformed high-frame-rate Onvier containers were decoded
non-destructively to stable 640x360/25 fps review copies. Frames were sampled at
3 fps, and the split was kept source-safe: the first whole video belongs only
to training and the second whole video belongs only to validation.

The resulting curated pilot dataset contains 292 training images (200
human-labeled static images plus 92 reviewed video pseudo-labels) and 70
validation frames from the separate video. Twenty-nine occluded or unreliable
training frames were rejected. Because the validation labels were generated by
the static teacher model, the validation set is useful for candidate screening
but is not independent ground truth and its metrics are optimistic.

`K230-H-YOLO11-03_pilot_video_20260730` is the new preserved model candidate.
YOLO11n at 320x320 early-stopped at epoch 80, with the best checkpoint from
epoch 55. A separate host validation run reported precision 0.9987, recall
1.0000, mAP50 0.9950 and mAP50-95 0.8731. ONNX Runtime accepted the fixed
1x3x320x320 export, and nncase 2.9.0 produced a 3,040,752-byte K230 UInt8
KModel. These are training, host inference and conversion results only; the
new KModel has not yet been loaded or benchmarked on real K230 hardware.
H01-H07 and their previously tested model remain unchanged.

`K230-H08_pilot_yolo_lcd_fps.py` is the deliberately minimal real-camera
smoke-test candidate for the new KModel. It uses only LCD background video,
one RGB YOLO input, detection overlay and one-second FPS/inference reporting;
RTSP, Wi-Fi, Kalman prediction and all control interfaces are absent. H08
requires the new model at an independent SD-card path. It was initially
host-syntax-tested and its first real K230 result is recorded below.

H08 then completed its first real K230 run. After startup it sustained roughly
37.4-38.4 end-to-end display FPS with approximately 19.6-20.0 ms YOLO
inference. Detection was usually present and the supplied phone video showed
high confidence around 0.85-0.95, but serial output also contained transient
zero- and two-detection windows. The moving-box lag seen on the LCD is mainly
architectural: channel 0 continues displaying newer video while the channel 2
result is computed and drawn about one frame later.

`K230-H08B_sync_frame_yolo_lcd_fps.py` preserves H08 and tests the alternative
visual behavior requested by the user. It disables the independent channel 0
background, converts the exact RGBP inference frame to RGB888, draws only the
highest-confidence detection on that same frame, and submits the composition
to the LCD. The whole image will be delayed by processing, but box and ball
should remain frame-aligned like the offline prediction video. Its conversion
cost, resulting FPS and actual K230 compatibility remain hardware-unverified.

H08B's first hardware run produced a corrupt magenta dot-pattern image while
the subsequently drawn green text remained readable. FPS and inference timing
were normal, but nearly all frames reported no ball. This is evidence that the
firmware's direct RGBP888 `Image.to_rgb888()` path did not create a valid
packed-RGB display image; H08B is stopped and its detection result is not used
to judge model accuracy.

`K230-H08C_sync_rgb888_yolo_lcd_fps.py` is the preserved follow-up candidate.
It requests one packed Sensor.RGB888 frame, explicitly copies HWC data to CHW
for YOLO, draws the best detection on the original packed frame, and retains
two submitted images to protect zero-copy LCD scanout. This should provide the
requested same-frame visual result without H08B's unsupported conversion path,
but its copy time, FPS, memory stability and detection correctness still need
a real K230 run.

H08C then produced the requested same-frame visual behavior on real hardware,
but sustained only about 21.6-22.0 FPS. Its measured CPU HWC-to-CHW copy was
22.8-23.1 ms, YOLO was about 20.6 ms, and LCD submission was about 1.4-1.7 ms.
The approximately 23 ms copy is therefore the dominant avoidable bottleneck;
the result validates synchronization but is not the preferred performance path.

`K230-H08D_sync_rgb_packed_ai2d.py` removes that copy by using the official
AI2D `RGB_packed` input format with packed shape 1x360x640x3 and NCHW model
output. The original RGB888 frame still receives the best box and goes to the
LCD. The user has now run H08D on real K230 hardware and reports that image,
detection and moving-box alignment are stable. It is the current same-frame
visual baseline; long-run and full-travel tests remain incomplete.

`K230-H09_yolo_1d_gray_tracker.py` was then tested by video. It did not reach
the intended near-60 fresh-coordinate rate: fresh measurements fell from about
38 to 19.7, 9.0 and 0 during loss. The apparent cross jumping onto the pipe
axis occurred during `PRED_ONLY`, because the old debug path displayed a
prediction whose y coordinate was snapped to the estimated axis. Its live
background and tracker also came from different sensor channels, recreating
visual trailing. H09 is now marked tested but unstable/stopped for control;
predicted-only points are neither drawn nor reported as valid positions.

`K230-H08E_sync_yolo_position_cm.py` preserves H08D's same-frame pipeline and
adds only a centre line, current YOLO centre cross, horizontal pixel offset and
provisional centimetre conversion. The user's known 2.30 cm displacement was
previously displayed as about 3.65 cm with the old 18.0505 px/cm scale, giving
a provisional one-point scale of 28.645425 px/cm. It is labelled `CAL1`; final
calibration still requires several fixed-camera known-position measurements.

The user correctly observed that the oblique top-down camera produces a
position-dependent pixel scale and that the image ends may also contain lens
distortion. `K230-H08F_multipoint_calibration.py` therefore preserves H08D's
same-frame detector and uses the LCKFB board's official GPIO53 user key mapping
to collect 45 centre samples at each physical reference. Its first revision
incorrectly assumed that the pipe already had many known centimetre marks.
The practical revision uses the known 25 cm pipe and 1.0 cm ball:
left contact, physical centre and right contact correspond to ball-centre
positions -12.0, 0 and +12.0 cm. It accepts a point only when x/y spread is at
most 6 pixels and prints a median `(cm, x, y)` table. H08F itself performs no
centimetre conversion or control and is host-syntax-tested only.

The related video-dataset task was re-read on 2026-07-31. Its H08 work ended at
H08D, confirming about 40.3-40.9 FPS, 20.6-20.7 ms inference and stable
same-frame display. This task subsequently added H08E and H08F, so the latest
H08-series identifier before the ROI experiment was H08F, while H08D remained
the performance baseline.

`K230-H-YOLO11-04_roi_320x96_20260731` reuses the exact HYOLO11-03 YOLO11n
weights without retraining. Ultralytics exported a fixed 1x3x96x320 ONNX with
1x5x630 output, versus 1x5x2100 for the 320-square model. All 20 calibration
images and all 70 old validation-video centre crops exceeded confidence 0.40;
the same teacher-assisted validation limitation still applies. nncase 2.9.0
converted the model to a 2,940,944-byte K230 UInt8 KModel.

`K230-H08G_roi_320x96_fps.py` preserves H08D's packed-RGB same-frame display,
but AI2D crops a configurable 640x192 band and resizes it to the rectangular
model. The 640x192 and 320x96 shapes share a 10:3 aspect ratio and are
stride-32 compatible. The user reports that the real K230 test detects well
and reaches nearly 57 FPS. Raw continuous logs, endpoint/empty-pipe tests and
long-run stability evidence still need to be archived.

`K230-H08H_roi_ruler_uart.py` preserves H08G and adds the first controller
handoff candidate. Screen x=320 is fixed at 0 cm; configurable x=20 and x=620
endpoint markers represent -12.5 and +12.5 cm. Left and right spans are mapped
separately to reduce first-order perspective asymmetry. UART1 uses K230 IO3 TX
and IO4 RX at 115200 8N1. Each fresh position is sent as
`$B,+03.42#`/`$B,-03.42#`; loss or out-of-range sends `$N#`. STM32 must reject
malformed/out-of-range frames and invalidate data after 100 ms without a fresh
valid frame. H08H is host-syntax-tested only; its UART link, ruler overhead,
FPS and motor-control behavior remain hardware-unverified.

`K230-H08I_roi_ruler_uart2.py` preserves H08H's V1 frames and
left-negative/right-positive coordinates, but moves the K230 port to the
board-side UART2 mapping: IO11 TX and IO12 RX at 115200 8N1. H08H remains
unchanged. H08I requires a real K230-to-STM32 receive test before motor motion.

The user subsequently confirmed that H08I's side UART2 reaches the
STM32F103VET6 and that the OLED updates with K230 position data. The first H02
K1 attempt produced no visible state change. Source inspection found that an
arm-rejection message could be overwritten by the next valid vision frame.
`STM32-H03_pd_manual_tune` preserves the safety gates, latches K1 feedback on
the OLED, continuously shows `K1:READY` or a `NO:*` blocker, and starts with
more conservative PD and motion limits. H03 remains hardware-unverified.

After the camera and mechanism were fixed, the user manually compared H08I
against physical ball-centre marks. Approximate H08I readings at physical
`-10/-5/0/+5/+10 cm` were `-9.60/-5.73/0/+4.73/+9.80 cm`. A separate
COM7 zero capture showing `+0.21 cm` is excluded because the user confirmed
that the ball moved during that sample. The endpoint photo shows both cyan
`+/-12.5 cm` markers approximately aligned with the usable white pipe ends;
the sign-changing negative-side error also cannot be corrected by one endpoint
shift. `K230-H08J_multipoint_ruler_uart2.py` therefore preserves H08I and its
endpoint pixels while applying one monotonic piecewise table to measurements,
UART output and ruler ticks. It passed host syntax and mapping self-checks, but
the user-supplied measurements are approximate and H08J remains unverified on
K230.

The user then supplied a denser fixed-camera left-side dataset: physical
`-10.55/-8.95/-6.40/-3.65/-3.10/-2.30/-1.20/0 cm` produced H08I readings
`-10.43/-8.66/-5.70/-3.20/-2.73/-2.11/-1.09/0 cm`. The ball touching the
left end produced about `-11.80 cm`, treated as a physical `-12.00 cm`
ball-centre position from the 25 cm pipe and approximately 1 cm ball. The user
also reported that the right-side error is no more than about 0.1 cm.
`K230-H08K_left_refined_ruler_uart2.py` supersedes H08J as the current
calibration candidate: it uses the dense left points, preserves exact identity
mapping on the complete right half, and leaves the photographed endpoint
pixels at 20/320/620. Host checks passed for syntax, exact anchor mapping,
full-range monotonicity and right-side identity. H08K remains hardware-
unverified; K1 must remain unpressed until the left points and right-side
`+5/+10 cm` checks are captured through H10T.

Before H08K hardware validation, further checks produced physical-to-H08I
readings `-7.50 -> -7.68 cm` and `-4.10 -> -4.46 cm`, opposite to the earlier
left-side trend. The user then found that the pipe had been placed skewed
toward the right and that the distant right side also had error. This
invalidates the geometry behind both H08J and H08K; both are now STOPPED and
retained only as history. The recommended K230 program rolls back to unchanged
H08I. Mechanically lock and align the pipe/camera before collecting any new
calibration table; do not compensate a movable pose in software.

With the current pose then measured again, physical
`-4.10/-7.45/-10.00 cm` produced H08I readings
`-3.96/-7.20/-9.60 cm` (the omitted signs in the first two reported values
are interpreted as left/negative). These three points are mutually consistent
with the user's geometry hypothesis: camera-to-pipe distance `23.2 cm` and an
effective left depth angle of `2 * 2.29 = 4.58 degrees`. Applying
`s=r*D/(D+r*sin(4.58 deg))` produces `-4.015/-7.383/-9.928 cm`, leaving only
`0.085/0.067/0.072 cm` error. `K230-H08L_left_geometry_uart2.py` is therefore
an independent geometry candidate derived from unchanged H08I. Its entire
right half is identity-mapped; the formula and inverse are shared by UART
measurement and ruler drawing. Host checks passed for syntax, monotonicity,
inverse consistency, endpoint clamping and exact right-side identity. H08L is
not hardware-verified and K1 must remain unpressed during its mark-by-mark
COM7 validation.

For computer-side AI-assisted tuning, H08L now enables the official CanMV
ST7701 IDE mirror with `IDE_MIRROR_ENABLED=True` / `to_ide=True`. Detection,
geometry and UART frames are unchanged, but the mirror's hardware FPS cost is
not yet measured. The computer enumerates the user's ST-LINK as
`VID_0483&PID_3748`, and Keil uVision is available at
`D:\keil5\UV4\UV4.exe`. STM32CubeProgrammer/ST-LINK_CLI are not installed in
the searched locations, and the current H10T Keil project is saved with its
previous UL2/CMSIS-DAP flash selection. Do not invoke blind command-line
flashing; select/verify ST-LINK before the first AI-tuned firmware write.

H10T status semantics were also clarified from source. `HOLD:0` means the
controller is armed with fixed target 0 cm; it is expected even while the ball
is at +2 cm, where `E` and `U` show the active correction. A measurement at
or beyond `+/-10 cm` deliberately disarms with `BALL:EDGE`, so returning to
the safe region requires a new K1 press. This safety latch remains unchanged;
COM7 evidence is required to determine whether a run that appeared to stop
near 8 cm briefly crossed the 10 cm raw/filtered edge.

The first H08L computer-tuning baseline kept K1 unpressed and recorded 150
valid H10T frames in 14.9 seconds at exactly 10.00 Hz. Flags were `0x1B`,
armed-frame count and transmit-drop count were zero, status remained
`K1:READY`, filtered/raw position stayed at +0.21 cm, command stayed zero and
Emm actual angle stayed +0.05 degrees. K230 sequence 6053 to 6895 corresponds
to 56.51 fresh measurements/s, close to the earlier 57.1 FPS baseline.
Windows screen capture works, but the captured CanMV window showed only the
editor rather than the frame buffer, so IDE mirroring is not yet verified.
H08L now displays build tag `H08L-I1`; the IDE file must be reloaded and the
tag observed before an armed test.

The first H03 photo showed `X=+3.54 cm`, `NO:X`, motor `READY`, and actual
angle `A=0.0`. This confirms K1 was blocked by H03's center-start gate rather
than by the motor link. `STM32-H04_task3_sequence` now requires the ball to be
stationary near zero, then K1 automatically runs `+5 cm -> -5 cm` and holds
at -5 cm. Position and speed windows govern reversal/completion, the task
times out at 5 s, and all prior visual, edge, motor and emergency protections
remain. H04 is host-built but hardware-unverified.

The next H04 photo showed `X=+0.54 cm`, `A=+2.6 degrees`, `S=1.2 s`, and
`MTR:TRK / FAULT`. The motor had therefore moved; the stop came from comparing
unified command sign against an as-yet uncalibrated feedback sign.
`STM32-H05_task3_relaxed_tuning` removes that false tracking lock and changes
the 5 s limit into an overrun indication that continues control. It retains
K3, stale/lost vision, ball-edge, communication and near-mechanical-angle
stops. H05 is host-built but hardware-unverified.

The user then reported that the few-degree command did not create enough rod
tilt to move the ball. Reapplying the measured 2.3 cm crank radius and 23.6 cm
rod action arm shows that 3 motor degrees produces only about 0.29 rod degrees
near level; 10/15/20 motor degrees correspond to approximately
0.97/1.45/1.91 rod degrees. `STM32-H06_task3_geometry_gain` therefore raises
the motor-domain PD scale: the initial center-to-+5 error requests about
15 motor degrees, with a 22-degree command limit. The task target remains +5
until the measured ball enters the +5 position-and-speed window; only then
does it switch to -5. A subsequent H06 hardware run showed that the right-side
+5 cm stop was comparatively accurate, but the ball still carried excessive
speed after crossing the center toward the left and left the pipe before
settling at -5 cm. H06 therefore has only partial hardware evidence and has not
passed the third task.

`STM32-H07_task3_left_brake` preserves the H06 +5 cm behavior and its
right-to-center return. After the ball enters the negative/left half, it uses
a lower 12-degree drive limit, slower tilt buildup and stronger velocity
damping. At -2.0 cm it enters a second brake zone with still stronger damping.
Command buildup and command reduction/reversal have separate slew limits so
that reducing acceleration does not also delay leveling or counter-tilt.
H07 was rebuilt with Keil ARMCC at 0 errors and 0 warnings. Its hardware run
did not throw the ball immediately, but stopped early at approximately -4 cm
and never entered the -5 +/-0.6 cm completion window, so H07 was not accepted.

`STM32-H08_task3_physics_profile` replaces the fixed left-side gain zones with
a model-based velocity profile. Each fresh K230 position and its VET6 receive
timestamp update filtered position, finite-difference velocity and
finite-difference acceleration. Remaining distance generates a continuous
speed reference using `sqrt(2*a*d)`. Velocity and acceleration feedback
produce a desired ball acceleration, which is converted to motor angle using
the solid-sphere `(5/7)g sin(theta)` model and the measured 2.3/23.6 mechanism
ratio. The OLED exposes actual velocity, reference velocity, acceleration and
motor command for tuning. H08 is host-built at 0 errors and 0 warnings but
remains hardware-unverified.

`STM32-H09_task3_window_velocity` is preserved as the partially
hardware-verified third-task baseline. `STM32-H10_center_hold_window_velocity`
adapts that controller into a stationary-vehicle centre-hold candidate with a
fixed 0 cm target, K1 hold, K2 cancel, K3 emergency stop, extended Emm move
timeout, visual-loss recovery and a limited near-centre integral correction.
H10 is not a complete fourth-task implementation and its latest integral
revision remains hardware-unverified.

`STM32-H10T_center_hold_uart4_telemetry` independently preserves H10 and adds
only a TX-only 115200 8N1 UART4 stream on PC10. At approximately 10 Hz it emits
compact ASCII frames containing K230 sequence, freshness/arm/motor flags,
filtered/raw position, velocity, error, integral, requested motor angle, Emm
actual angle and status text. UART4 RX is not enabled, so this candidate does
not accept computer control. Keil ARMCC full rebuild passed with 0 errors and
0 warnings, and all `STEP_*`/`BALL_*` definitions match H10. DL-20/CH340 COM3
reception initially remained at zero bytes after flashing, including passive
scans at all DL-20-supported baud rates. The user then found the DL-20 serial
RX/TX wires were reversed. After correcting them without changing H10T,
COM3 received 150 complete frames in 15 seconds. Every timestamp interval was
100 ms, giving exactly 10.00 Hz, and the transmit-drop field remained zero.
The observed `0x18` flags showed that the Emm link and enable state were ready.
`k230_seq=0` and `NO:VISION` showed that K230 vision input was not active in
that isolated telemetry test. UART4/PC10, DL-20, CH340 COM3 and the H10T frame
format therefore have real-hardware evidence; the latest H10 centre-hold
integral behavior remains unverified.

With K230-H08I then running and K1 left unpressed, a 30-second read-only H10T
capture produced 299 complete parsed samples at an exact 10.00 Hz with zero
reported transmit drops. Every sample had flags `0x1B`, showing fresh vision,
a ready position filter, and linked/enabled Emm while control remained
disarmed. K230 sequence advanced from 3336 to 5037, corresponding to about
57.1 fresh measurements per second. The ball was manually moved from -5.40 to
+12.33 cm while requested motor angle stayed zero and actual angle remained
near zero. At positions beyond the +/-10 cm safety edge the displayed status
became `NO:VISION` because the safety logic clears the valid-frame streak;
the fresh-vision flag and advancing sequence confirmed this was not a K230
transport loss. Centre-hold control was not exercised in this capture.

`STM32-H10T2_center_hold_usart2_telemetry` is the independent physical-port
experiment created before the RX/TX reversal was discovered. It passed a Keil
ARMCC full rebuild with 0 errors and 0 warnings, but it was not flashed and is
stopped because the original H10T UART4 path works after correcting the wires.

## Current Blockers

- Exact K230 board and Wi-Fi hardware are not yet recorded.
- Exact glass-to-glass latency has not yet been measured.
- Camera mounting height, field of view, latency, RF range, full-test recording,
  and playback are not yet verified.
- The pilot video model still needs an isolated K230 load/detection/FPS test.
- Final installed-camera data cannot be collected until the printed structure
  fixes camera pose, pipe geometry, vibration and operating distance.

## ESP32-S3 Image-Only Side Experiment

`ESP32-H01_mjpeg_ap_only` was compiled with the official Espressif Arduino
2.0.11 core, backed up, flashed, and tested on the purchased ESP32-S3-Cam
module. The board identifies as ESP32-S3 revision v0.2 with 8 MB flash,
approximately 7 MB usable PSRAM, and a GC2145 sensor. AP creation and browser
MJPEG display work, and the user reports lower subjective latency than the
seller firmware.

The measured 320x240 stream reaches only 7.1-8.3 fps at 0.22-0.26 Mbit/s.
Software JPEG takes 64.8-68.0 ms per frame because GC2145 has no native JPEG
output. The user reports visible stutter and insufficient resolution. This is
a partial hardware test whose performance is not accepted; recording,
ten-minute stability, and exact glass-to-glass latency remain untested.
Increasing resolution on this path is expected to reduce frame rate further,
so it is not a route to 1K 60 fps. K230-H01 remains the proven project video
baseline.

`ESP32-H04_gc2145_rtsp_mjpeg` is the preserved follow-up after the H03 HTTP
stream produced one valid JPEG frame and then blocked in network sending for
approximately 4.5-4.8 seconds. H04 keeps the same 480x320 GC2145 YUV422 and
esp_new_jpeg 0.6.1 software encoder, but replaces browser HTTP streaming with
RTSP plus RFC 2435 RTP/JPEG. Its locally vendored MIT RTSP server was corrected
to send only the JPEG entropy scan, advertise 4:2:0 as RTP/JPEG Type 1, and use
the AP address in SDP. H04 compiled, flashed, and booted on the real module;
Onvier/VLC playback, continuous motion, FPS, latency, recording, and stability
are not yet verified. This remains MJPEG, not H.264.
