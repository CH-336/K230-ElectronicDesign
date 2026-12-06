"""
K230-H06B - RTSP + YOLO11 responsive Kalman local-LCD candidate

Status: CANDIDATE / NOT YET HARDWARE TESTED

This H06 derivative keeps the verified byte-mode RTSP and YOLO paths, but makes
the local-LCD tracker more responsive during acceleration. At high horizontal
speed the projected box is anchored closer to the newest YOLO measurement;
near rest it keeps stronger Kalman smoothing. A confirmed direction reversal
also damps stale velocity before the next prediction.

The RTSP stream intentionally remains raw, so its decoder path stays comparable
to H03. This candidate only measures the ball; it does not drive a stepper.
"""

import os
import time
import gc
import uctypes
import network
import multimedia as mm
import _thread

from libs.YOLO import YOLO11
from media.vencoder import *
from media.sensor import *
from media.media import *
from media.display import *
import image


CANDIDATE_ID = "K230-H06B"

# /sdcard/main.py starts immediately after power-on, unlike a manual IDE run.
# Give the camera, LCD and external Wi-Fi hardware a deterministic settle time.
BOOT_START_DELAY_MS = 3000

# Direct K230-to-tablet demo. Change to "STA" only when both devices must join
# an existing 2.4 GHz router.
NETWORK_MODE = "AP"

AP_SSID = "CHANGE_ME_SSID"
AP_PASSWORD = "CHANGE_ME_PASSWORD"

STA_SSID = "CHANGE_ME"
STA_PASSWORD = "CHANGE_ME"
NETWORK_TIMEOUT_S = 15

# Standard RTSP port 554 can be omitted from the tablet URL. A one-letter
# session keeps manual entry short.
RTSP_PORT = 554
RTSP_SESSION = "a"

# The current hardware only produced a decodable tablet stream through copied
# bytes. Do not switch this benchmark back to physical-address sending.
RTSP_SEND_MODE = "bytes"

VIDEO_WIDTH = 640
VIDEO_HEIGHT = 360
VIDEO_BIT_RATE_KBPS = 1000
VIDEO_FPS = 25
VIDEO_GOP = 25
VENC_BUFFER_COUNT = 8

# YOLO11 model supplied in 11023.tar.
KMODEL_PATH = "/sdcard/stellball/yolo11n_det_320.kmodel"
KMODEL_SEARCH_PATHS = (
    KMODEL_PATH,
    "/sdcard/yolo11n_det_320.kmodel",
    "/sdcard/11023/yolo11n_det_320.kmodel",
    "/sdcard/K230-H-YOLO11-01/yolo11n_det_320.kmodel",
)
MODEL_INPUT_SIZE = [320, 320]
LABELS = {0: "steel_ball"}
CONFIDENCE_THRESHOLD = 0.60
NMS_THRESHOLD = 0.45
MAX_BOXES_NUM = 5

# The AI channel and YOLO video result coordinates are deliberately identical.
AI_WIDTH = 640
AI_HEIGHT = 360

# The user-provided YOLO demo used this ST7701 800x480 display configuration.
# Set to False if the LCD is physically disconnected while testing RTSP only.
LOCAL_DISPLAY_ENABLED = True
LCD_WIDTH = 800
LCD_HEIGHT = 480
LCD_UPDATE_INTERVAL_FRAMES = 1

# Mount the camera so the pipe center is close to this value, then replace it
# with the measured center pixel. Positive offset means the ball is to the
# right of the pipe center in the current image orientation.
PIPE_CENTER_X = AI_WIDTH / 2

# Leave at 0.0 for pixel-only output. After measuring the visible pipe endpoints:
# PIXELS_PER_CM = (PIPE_RIGHT_X - PIPE_LEFT_X) / 25.0
PIXELS_PER_CM = 0.0

OFFSET_FILTER_ALPHA = 0.35
LOST_TARGET_MS = 150
REPORT_INTERVAL_MS = 1000
GC_INTERVAL_FRAMES = 30

# A constant-velocity Kalman filter is used only for the visual measurement.
# It predicts from the AI-frame capture time to the moment the OSD is shown,
# compensating for snapshot + NPU + render delay. It does not fix a motion-blur
# miss from the detector and it never sends a motor command.
KALMAN_ENABLED = True
KALMAN_MEASUREMENT_STD_PX = 4.0
KALMAN_ACCEL_STD_PX_S2 = 2600.0
KALMAN_MAX_SPEED_PX_S = 1800.0
KALMAN_MAX_UPDATE_GAP_MS = 150
# The user found 30 ms better than larger values on the current camera/LCD.
# This compensates fixed display latency only; filter response is tuned below.
OVERLAY_PREDICTION_LEAD_MS = 30
OVERLAY_MAX_PREDICTION_MS = 120

# Blend the latest measurement into the projected horizontal anchor. Slow
# motion keeps more smoothing; fast motion trusts the fresh YOLO centre more,
# reducing the acceleration lag of a pure constant-velocity Kalman position.
OVERLAY_ANCHOR_ALPHA_SLOW = 0.35
OVERLAY_ANCHOR_ALPHA_FAST = 0.90
OVERLAY_ANCHOR_FAST_START_PX_S = 120.0
OVERLAY_ANCHOR_FAST_FULL_PX_S = 700.0
OVERLAY_Y_ANCHOR_ALPHA = 0.35

# A single noisy box must not reverse the velocity estimate. Damping is applied
# only when both the old Kalman speed and frame-to-frame measured speed are
# substantial and point in opposite directions.
REVERSAL_MIN_FILTER_SPEED_PX_S = 250.0
REVERSAL_MIN_MEASURED_SPEED_PX_S = 350.0
REVERSAL_VELOCITY_RETAIN = 0.20


def wait_for_ip(nic, timeout_s):
    start_ms = time.ticks_ms()
    timeout_ms = timeout_s * 1000

    while True:
        ip_address = nic.ifconfig()[0]
        if ip_address != "0.0.0.0":
            return ip_address

        if time.ticks_diff(time.ticks_ms(), start_ms) >= timeout_ms:
            raise RuntimeError("network did not obtain an IP address")

        os.exitpoint()
        time.sleep_ms(100)


def start_network():
    if NETWORK_MODE == "AP":
        if len(AP_PASSWORD) < 8:
            raise ValueError("AP_PASSWORD must contain at least 8 characters")

        nic = network.WLAN(network.AP_IF)
        nic.config(ssid=AP_SSID, key=AP_PASSWORD)
        nic.active(True)
        ip_address = wait_for_ip(nic, NETWORK_TIMEOUT_S)

        print("[%s] Wi-Fi AP ready" % CANDIDATE_ID)
        print("SSID:", AP_SSID)
        print("PASSWORD:", AP_PASSWORD)
        print("NETWORK:", nic.ifconfig())
        return nic, ip_address

    if NETWORK_MODE == "STA":
        if STA_SSID == "CHANGE_ME":
            raise ValueError("set STA_SSID and STA_PASSWORD before using STA mode")

        nic = network.WLAN(network.STA_IF)
        nic.active(True)
        nic.connect(STA_SSID, STA_PASSWORD)

        start_ms = time.ticks_ms()
        while not nic.isconnected():
            if time.ticks_diff(time.ticks_ms(), start_ms) >= NETWORK_TIMEOUT_S * 1000:
                raise RuntimeError("Wi-Fi STA connection timed out")
            os.exitpoint()
            time.sleep_ms(100)

        ip_address = wait_for_ip(nic, NETWORK_TIMEOUT_S)
        print("[%s] Wi-Fi STA connected" % CANDIDATE_ID)
        print("NETWORK:", nic.ifconfig())
        return nic, ip_address

    raise ValueError("NETWORK_MODE must be 'AP' or 'STA'")


def resolve_kmodel_path():
    for path in KMODEL_SEARCH_PATHS:
        try:
            os.stat(path)
            print("[%s] model found: %s" % (CANDIDATE_ID, path))
            return path
        except OSError:
            pass

    print("[%s] YOLO model was not found." % CANDIDATE_ID)
    print("Copy yolo11n_det_320.kmodel to the K230 SD card.")
    print("Searched paths:")
    for path in KMODEL_SEARCH_PATHS:
        print(" ", path)
    raise OSError("YOLO model missing on K230 SD card")


class ConstantVelocityKalman2D:
    """Small 2-D constant-velocity Kalman tracker for one selected ball."""

    def __init__(self):
        self.valid = False
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.px00 = 0.0
        self.px01 = 0.0
        self.px10 = 0.0
        self.px11 = 0.0
        self.py00 = 0.0
        self.py01 = 0.0
        self.py10 = 0.0
        self.py11 = 0.0
        self.state_ms = None
        self.last_measured_x = 0.0
        self.last_measured_y = 0.0

    def reset(self, x, y, now_ms):
        measurement_variance = KALMAN_MEASUREMENT_STD_PX ** 2
        self.valid = True
        self.x = x
        self.y = y
        self.vx = 0.0
        self.vy = 0.0
        self.px00 = measurement_variance
        self.px01 = 0.0
        self.px10 = 0.0
        self.px11 = KALMAN_MAX_SPEED_PX_S ** 2
        self.py00 = measurement_variance
        self.py01 = 0.0
        self.py10 = 0.0
        self.py11 = KALMAN_MAX_SPEED_PX_S ** 2
        self.state_ms = now_ms
        self.last_measured_x = x
        self.last_measured_y = y

    @staticmethod
    def _predict_axis(position, velocity, p00, p01, p10, p11, dt_s):
        accel_variance = KALMAN_ACCEL_STD_PX_S2 ** 2
        dt2 = dt_s * dt_s
        dt3 = dt2 * dt_s
        dt4 = dt2 * dt2
        q00 = 0.25 * dt4 * accel_variance
        q01 = 0.5 * dt3 * accel_variance
        q11 = dt2 * accel_variance
        return (
            position + velocity * dt_s,
            velocity,
            p00 + dt_s * (p01 + p10) + dt2 * p11 + q00,
            p01 + dt_s * p11 + q01,
            p10 + dt_s * p11 + q01,
            p11 + q11,
        )

    @staticmethod
    def _update_axis(position, velocity, p00, p01, p10, p11, measurement):
        measurement_variance = KALMAN_MEASUREMENT_STD_PX ** 2
        innovation = measurement - position
        innovation_variance = p00 + measurement_variance
        if innovation_variance <= 0.0:
            return position, velocity, p00, p01, p10, p11

        gain_position = p00 / innovation_variance
        gain_velocity = p10 / innovation_variance
        new_position = position + gain_position * innovation
        new_velocity = velocity + gain_velocity * innovation
        new_p00 = p00 - gain_position * p00
        new_p01 = p01 - gain_position * p01
        new_p10 = p10 - gain_velocity * p00
        new_p11 = p11 - gain_velocity * p01
        symmetric_p01 = 0.5 * (new_p01 + new_p10)
        return (
            new_position,
            new_velocity,
            new_p00,
            symmetric_p01,
            symmetric_p01,
            new_p11,
        )

    @staticmethod
    def _limit_speed(speed):
        if speed > KALMAN_MAX_SPEED_PX_S:
            return KALMAN_MAX_SPEED_PX_S
        if speed < -KALMAN_MAX_SPEED_PX_S:
            return -KALMAN_MAX_SPEED_PX_S
        return speed

    def update(self, measured_x, measured_y, measurement_ms):
        if not self.valid:
            self.reset(measured_x, measured_y, measurement_ms)
            return

        elapsed_ms = time.ticks_diff(measurement_ms, self.state_ms)
        if elapsed_ms <= 0 or elapsed_ms > KALMAN_MAX_UPDATE_GAP_MS:
            self.reset(measured_x, measured_y, measurement_ms)
            return

        dt_s = elapsed_ms / 1000.0
        measured_vx = (measured_x - self.last_measured_x) / dt_s
        measured_vy = (measured_y - self.last_measured_y) / dt_s
        reverse_x = (
            abs(self.vx) >= REVERSAL_MIN_FILTER_SPEED_PX_S
            and abs(measured_vx) >= REVERSAL_MIN_MEASURED_SPEED_PX_S
            and self.vx * measured_vx < 0.0
        )
        reverse_y = (
            abs(self.vy) >= REVERSAL_MIN_FILTER_SPEED_PX_S
            and abs(measured_vy) >= REVERSAL_MIN_MEASURED_SPEED_PX_S
            and self.vy * measured_vy < 0.0
        )
        if reverse_x:
            self.vx *= REVERSAL_VELOCITY_RETAIN
        if reverse_y:
            self.vy *= REVERSAL_VELOCITY_RETAIN

        (
            self.x,
            self.vx,
            self.px00,
            self.px01,
            self.px10,
            self.px11,
        ) = self._predict_axis(
            self.x,
            self.vx,
            self.px00,
            self.px01,
            self.px10,
            self.px11,
            dt_s,
        )
        (
            self.y,
            self.vy,
            self.py00,
            self.py01,
            self.py10,
            self.py11,
        ) = self._predict_axis(
            self.y,
            self.vy,
            self.py00,
            self.py01,
            self.py10,
            self.py11,
            dt_s,
        )
        (
            self.x,
            self.vx,
            self.px00,
            self.px01,
            self.px10,
            self.px11,
        ) = self._update_axis(
            self.x,
            self.vx,
            self.px00,
            self.px01,
            self.px10,
            self.px11,
            measured_x,
        )
        (
            self.y,
            self.vy,
            self.py00,
            self.py01,
            self.py10,
            self.py11,
        ) = self._update_axis(
            self.y,
            self.vy,
            self.py00,
            self.py01,
            self.py10,
            self.py11,
            measured_y,
        )
        self.vx = self._limit_speed(self.vx)
        self.vy = self._limit_speed(self.vy)
        self.state_ms = measurement_ms
        self.last_measured_x = measured_x
        self.last_measured_y = measured_y

    @staticmethod
    def _horizontal_anchor_alpha(speed):
        speed = abs(speed)
        if speed <= OVERLAY_ANCHOR_FAST_START_PX_S:
            return OVERLAY_ANCHOR_ALPHA_SLOW
        if speed >= OVERLAY_ANCHOR_FAST_FULL_PX_S:
            return OVERLAY_ANCHOR_ALPHA_FAST

        ratio = (
            (speed - OVERLAY_ANCHOR_FAST_START_PX_S)
            / (OVERLAY_ANCHOR_FAST_FULL_PX_S - OVERLAY_ANCHOR_FAST_START_PX_S)
        )
        return OVERLAY_ANCHOR_ALPHA_SLOW + ratio * (
            OVERLAY_ANCHOR_ALPHA_FAST - OVERLAY_ANCHOR_ALPHA_SLOW
        )

    def project(self, target_ms):
        if not self.valid:
            return None

        elapsed_ms = time.ticks_diff(target_ms, self.state_ms)
        if elapsed_ms < 0:
            elapsed_ms = 0
        if elapsed_ms > OVERLAY_MAX_PREDICTION_MS:
            elapsed_ms = OVERLAY_MAX_PREDICTION_MS
        dt_s = elapsed_ms / 1000.0
        anchor_alpha_x = self._horizontal_anchor_alpha(self.vx)
        anchor_x = self.x + anchor_alpha_x * (self.last_measured_x - self.x)
        anchor_y = self.y + OVERLAY_Y_ANCHOR_ALPHA * (
            self.last_measured_y - self.y
        )
        return anchor_x + self.vx * dt_s, anchor_y + self.vy * dt_s


class BallRtspYoloBenchmark:
    def __init__(self):
        self.width = ALIGN_UP(VIDEO_WIDTH, 16)
        self.height = VIDEO_HEIGHT
        self.venc_chn = None

        self.sensor = None
        self.encoder = None
        self.link = None
        self.rtsp_server = None
        self.yolo = None
        self.kmodel_path = None
        self.video_chn = CAM_CHN_ID_0
        self.local_display_ready = False
        self.osd_img = None
        self.tracker = ConstantVelocityKalman2D()
        self.last_box_width = 0.0
        self.last_box_height = 0.0

        self.encoder_created = False
        self.encoder_started = False
        self.sensor_started = False
        self.rtsp_started = False

        self.stream_thread_running = False
        self.stream_thread_done = True
        self.stream_thread_error = None
        self.stream_frame_count = 0
        self.stream_byte_count = 0

    def start(self):
        self.kmodel_path = resolve_kmodel_path()

        self.sensor = Sensor()
        self.sensor.reset()

        if LOCAL_DISPLAY_ENABLED:
            Display.init(
                Display.ST7701,
                width=LCD_WIDTH,
                height=LCD_HEIGHT,
                osd_num=1,
                to_ide=False,
            )
            self.sensor.set_framesize(
                width=LCD_WIDTH,
                height=LCD_HEIGHT,
                chn=CAM_CHN_ID_0,
            )
            self.sensor.set_pixformat(
                Sensor.YUV420SP,
                chn=CAM_CHN_ID_0,
            )
            Display.bind_layer(
                **self.sensor.bind_info(chn=CAM_CHN_ID_0),
                layer=Display.LAYER_VIDEO1
            )
            self.osd_img = image.Image(
                LCD_WIDTH,
                LCD_HEIGHT,
                image.ARGB8888,
            )
            self.local_display_ready = True
            self.video_chn = CAM_CHN_ID_1

        self.sensor.set_framesize(
            width=self.width,
            height=self.height,
            chn=self.video_chn,
            alignment=12,
        )
        self.sensor.set_pixformat(Sensor.YUV420SP, chn=self.video_chn)
        self.sensor.set_framesize(
            width=AI_WIDTH,
            height=AI_HEIGHT,
            chn=CAM_CHN_ID_2,
        )
        self.sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_2)

        self.encoder = Encoder()
        self.encoder.SetOutBufs(
            VENC_BUFFER_COUNT,
            self.width,
            self.height,
        )

        channel_attributes = ChnAttrStr(
            self.encoder.PAYLOAD_TYPE_H264,
            self.encoder.H264_PROFILE_BASELINE,
            self.width,
            self.height,
            bit_rate=VIDEO_BIT_RATE_KBPS,
            gopLen=VIDEO_GOP,
            src_frame_rate=VIDEO_FPS,
            dst_frame_rate=VIDEO_FPS,
        )
        self.encoder.Create(channel_attributes)
        self.encoder_created = True
        self.venc_chn = self.encoder.chn

        self.link = MediaManager.link(
            self.sensor.bind_info(chn=self.video_chn)["src"],
            (VIDEO_ENCODE_MOD_ID, VENC_DEV_ID, self.venc_chn),
        )

        self.yolo = YOLO11(
            task_type="detect",
            mode="video",
            kmodel_path=self.kmodel_path,
            labels=LABELS,
            rgb888p_size=[AI_WIDTH, AI_HEIGHT],
            model_input_size=MODEL_INPUT_SIZE,
            display_size=[AI_WIDTH, AI_HEIGHT],
            conf_thresh=CONFIDENCE_THRESHOLD,
            nms_thresh=NMS_THRESHOLD,
            max_boxes_num=MAX_BOXES_NUM,
            debug_mode=0,
        )
        self.yolo.config_preprocess()

        self.rtsp_server = mm.rtsp_server()
        self.rtsp_server.rtspserver_init(RTSP_PORT)
        self.rtsp_server.rtspserver_createsession(
            RTSP_SESSION,
            mm.multi_media_type.media_h264,
            False,
        )
        self.rtsp_server.rtspserver_start()
        self.rtsp_started = True

        self.encoder.Start()
        self.encoder_started = True
        self.sensor.run()
        self.sensor_started = True

        self.stream_thread_done = False
        self.stream_thread_running = True
        _thread.start_new_thread(self._stream_worker, ())

    def _stream_worker(self):
        stream_data = StreamData()
        try:
            while self.stream_thread_running:
                os.exitpoint()

                get_stream_result = self.encoder.GetStream(stream_data)
                if get_stream_result not in (0, None):
                    continue

                try:
                    for pack_index in range(stream_data.pack_cnt):
                        data_size = stream_data.data_size[pack_index]
                        payload = bytes(
                            uctypes.bytearray_at(
                                stream_data.data[pack_index],
                                data_size,
                            )
                        )
                        self.rtsp_server.rtspserver_sendvideodata(
                            RTSP_SESSION,
                            payload,
                            data_size,
                            1000,
                        )
                        self.stream_byte_count += data_size
                    self.stream_frame_count += 1
                finally:
                    self.encoder.ReleaseStream(stream_data)
        except BaseException as error:
            self.stream_thread_error = repr(error)
            print("[%s] RTSP worker failure: %r" % (CANDIDATE_ID, error))
        finally:
            self.stream_thread_running = False
            self.stream_thread_done = True

    @staticmethod
    def _select_detection(result):
        if not result or not result[0]:
            return None

        boxes = result[0]
        scores = result[2]
        best_index = 0
        best_score = scores[0]

        for index in range(1, len(boxes)):
            if scores[index] > best_score:
                best_index = index
                best_score = scores[index]

        box = boxes[best_index]
        x = float(box[0])
        y = float(box[1])
        width = float(box[2])
        height = float(box[3])
        return x, y, width, height, float(best_score)

    def _draw_local_debug(
        self,
        overlay_detection,
        predicted_offset_px,
        confidence,
        last_detection_ms,
        now_ms,
    ):
        if not self.local_display_ready:
            return

        self.osd_img.clear()
        center_x = int(PIPE_CENTER_X * LCD_WIDTH / AI_WIDTH)
        self.osd_img.draw_line(
            center_x,
            0,
            center_x,
            LCD_HEIGHT - 1,
            color=(255, 255, 255, 0),
            thickness=2,
        )

        if overlay_detection is not None:
            x, y, width, height, score = overlay_detection
            draw_x = int(x * LCD_WIDTH / AI_WIDTH)
            draw_y = int(y * LCD_HEIGHT / AI_HEIGHT)
            draw_w = int(width * LCD_WIDTH / AI_WIDTH)
            draw_h = int(height * LCD_HEIGHT / AI_HEIGHT)
            self.osd_img.draw_rectangle(
                draw_x,
                draw_y,
                draw_w,
                draw_h,
                color=(255, 0, 255, 0),
                thickness=3,
            )

        if last_detection_ms is None:
            status = "BALL NOT FOUND"
        else:
            age_ms = time.ticks_diff(now_ms, last_detection_ms)
            if age_ms > LOST_TARGET_MS or predicted_offset_px is None:
                status = "BALL LOST %dms" % age_ms
            else:
                status = "PRED %+0.1fpx  CONF %.2f" % (
                    predicted_offset_px,
                    confidence,
                )

        self.osd_img.draw_string_advanced(
            10,
            10,
            24,
            status,
            color=(255, 0, 255, 0),
        )
        Display.show_image(
            self.osd_img,
            0,
            0,
            Display.LAYER_OSD1,
        )

    def run_forever(self):
        ai_frame_count = 0
        report_frame_count = 0
        snapshot_time_us = 0
        inference_time_us = 0
        gc_time_us = 0
        last_report_ms = time.ticks_ms()
        last_report_stream_frames = self.stream_frame_count
        last_report_stream_bytes = self.stream_byte_count

        raw_offset_px = None
        filtered_offset_px = None
        predicted_offset_px = None
        last_confidence = 0.0
        last_detection_ms = None

        print("RTSP send mode:", RTSP_SEND_MODE)
        print(
            "AI coordinates: %dx%d, pipe center x=%.1f"
            % (AI_WIDTH, AI_HEIGHT, PIPE_CENTER_X)
        )
        print(
            "Kalman overlay: lead=%dms max=%dms"
            % (OVERLAY_PREDICTION_LEAD_MS, OVERLAY_MAX_PREDICTION_MS)
        )
        print("Raw RTSP has no detection overlay; use local LCD and serial metrics.")

        while True:
            os.exitpoint()

            if self.stream_thread_error is not None:
                raise RuntimeError(self.stream_thread_error)

            frame_capture_ms = time.ticks_ms()
            snapshot_start_us = time.ticks_us()
            frame_image = self.sensor.snapshot(chn=CAM_CHN_ID_2)
            frame_array = frame_image.to_numpy_ref()
            snapshot_time_us += time.ticks_diff(
                time.ticks_us(),
                snapshot_start_us,
            )

            inference_start_us = time.ticks_us()
            result = self.yolo.run(frame_array)
            inference_time_us += time.ticks_diff(
                time.ticks_us(),
                inference_start_us,
            )

            detection = self._select_detection(result)
            now_ms = time.ticks_ms()
            if detection is not None:
                x, y, width, height, confidence = detection
                ball_center_x = x + width / 2.0
                ball_center_y = y + height / 2.0
                raw_offset_px = ball_center_x - PIPE_CENTER_X
                if filtered_offset_px is None:
                    filtered_offset_px = raw_offset_px
                else:
                    filtered_offset_px += OFFSET_FILTER_ALPHA * (
                        raw_offset_px - filtered_offset_px
                    )
                if KALMAN_ENABLED:
                    self.tracker.update(
                        ball_center_x,
                        ball_center_y,
                        frame_capture_ms,
                    )
                last_confidence = confidence
                last_detection_ms = frame_capture_ms
                self.last_box_width = width
                self.last_box_height = height

            overlay_detection = None
            if last_detection_ms is not None:
                detection_age_ms = time.ticks_diff(now_ms, last_detection_ms)
                if detection_age_ms <= OVERLAY_MAX_PREDICTION_MS:
                    if KALMAN_ENABLED:
                        projected_center = self.tracker.project(
                            time.ticks_add(
                                now_ms,
                                OVERLAY_PREDICTION_LEAD_MS,
                            )
                        )
                    else:
                        projected_center = None

                    if projected_center is not None:
                        projected_x, projected_y = projected_center
                        predicted_offset_px = projected_x - PIPE_CENTER_X
                        overlay_detection = (
                            projected_x - self.last_box_width / 2.0,
                            projected_y - self.last_box_height / 2.0,
                            self.last_box_width,
                            self.last_box_height,
                            last_confidence,
                        )
                    elif detection is not None:
                        predicted_offset_px = raw_offset_px
                        overlay_detection = detection

            if ai_frame_count % LCD_UPDATE_INTERVAL_FRAMES == 0:
                self._draw_local_debug(
                    overlay_detection,
                    predicted_offset_px,
                    last_confidence,
                    last_detection_ms,
                    now_ms,
                )

            del result
            del frame_array
            del frame_image

            ai_frame_count += 1
            report_frame_count += 1

            if ai_frame_count % GC_INTERVAL_FRAMES == 0:
                gc_start_us = time.ticks_us()
                gc.collect()
                gc_time_us += time.ticks_diff(time.ticks_us(), gc_start_us)

            report_elapsed_ms = time.ticks_diff(now_ms, last_report_ms)
            if report_elapsed_ms >= REPORT_INTERVAL_MS:
                ai_fps = report_frame_count * 1000.0 / report_elapsed_ms
                stream_frames = (
                    self.stream_frame_count - last_report_stream_frames
                )
                stream_bytes = self.stream_byte_count - last_report_stream_bytes
                stream_fps = stream_frames * 1000.0 / report_elapsed_ms
                stream_kbps = stream_bytes * 8.0 / report_elapsed_ms

                if report_frame_count > 0:
                    snapshot_ms = (
                        snapshot_time_us / report_frame_count / 1000.0
                    )
                    inference_ms = (
                        inference_time_us / report_frame_count / 1000.0
                    )
                    gc_ms = gc_time_us / report_frame_count / 1000.0
                else:
                    snapshot_ms = 0.0
                    inference_ms = 0.0
                    gc_ms = 0.0

                if last_detection_ms is None:
                    ball_text = "ball=NOT_FOUND"
                else:
                    detection_age_ms = time.ticks_diff(
                        now_ms,
                        last_detection_ms,
                    )
                    if (
                        detection_age_ms > LOST_TARGET_MS
                        or predicted_offset_px is None
                    ):
                        ball_text = "ball=LOST age=%dms" % detection_age_ms
                    elif PIXELS_PER_CM > 0.0:
                        offset_cm = predicted_offset_px / PIXELS_PER_CM
                        ball_text = (
                            "pred=%.1fpx/%.2fcm v=%.0fpx/s conf=%.2f"
                            % (
                                predicted_offset_px,
                                offset_cm,
                                self.tracker.vx,
                                last_confidence,
                            )
                        )
                    else:
                        ball_text = (
                            "raw=%.1fpx filt=%.1fpx pred=%.1fpx "
                            "v=%.0fpx/s conf=%.2f"
                            % (
                                raw_offset_px,
                                filtered_offset_px,
                                predicted_offset_px,
                                self.tracker.vx,
                                last_confidence,
                            )
                        )

                print(
                    "[%s] AI=%.1ffps snap=%.2fms infer=%.2fms gc=%.2fms "
                    "RTSP=%.1ffps %.0fkbit/s %s"
                    % (
                        CANDIDATE_ID,
                        ai_fps,
                        snapshot_ms,
                        inference_ms,
                        gc_ms,
                        stream_fps,
                        stream_kbps,
                        ball_text,
                    )
                )

                report_frame_count = 0
                snapshot_time_us = 0
                inference_time_us = 0
                gc_time_us = 0
                last_report_ms = now_ms
                last_report_stream_frames = self.stream_frame_count
                last_report_stream_bytes = self.stream_byte_count

    def stop(self):
        self.stream_thread_running = False
        if not self.stream_thread_done:
            wait_start_ms = time.ticks_ms()
            while not self.stream_thread_done:
                if time.ticks_diff(
                    time.ticks_ms(),
                    wait_start_ms,
                ) >= 1500:
                    print("RTSP worker stop timeout")
                    break
                time.sleep_ms(20)

        if self.sensor_started:
            try:
                self.sensor.stop()
            except BaseException as error:
                print("sensor stop warning:", error)
            self.sensor_started = False

        if self.local_display_ready:
            try:
                Display.deinit()
            except BaseException as error:
                print("LCD cleanup warning:", error)
            self.local_display_ready = False
            self.osd_img = None

        if self.link is not None:
            try:
                self.link.destroy()
            except BaseException as error:
                print("media unlink warning:", error)
            self.link = None

        if self.encoder_started:
            try:
                self.encoder.Stop()
            except BaseException as error:
                print("encoder stop warning:", error)
            self.encoder_started = False

        if self.encoder_created:
            try:
                self.encoder.Destroy()
            except BaseException as error:
                print("encoder destroy warning:", error)
            self.encoder_created = False

        if self.yolo is not None:
            try:
                self.yolo.deinit()
            except BaseException as error:
                print("YOLO cleanup warning:", error)
            self.yolo = None

        try:
            MediaManager.deinit()
        except BaseException as error:
            print("media manager cleanup warning:", error)

        if self.rtsp_started:
            try:
                self.rtsp_server.rtspserver_stop()
                self.rtsp_server.rtspserver_deinit()
            except BaseException as error:
                print("RTSP stop warning:", error)
            self.rtsp_started = False


def main():
    os.exitpoint(os.EXITPOINT_ENABLE)

    if BOOT_START_DELAY_MS > 0:
        print(
            "[%s] boot settle wait: %dms"
            % (CANDIDATE_ID, BOOT_START_DELAY_MS)
        )
        boot_wait_start_ms = time.ticks_ms()
        while time.ticks_diff(
            time.ticks_ms(),
            boot_wait_start_ms,
        ) < BOOT_START_DELAY_MS:
            os.exitpoint()
            time.sleep_ms(50)

    nic = None
    benchmark = BallRtspYoloBenchmark()

    try:
        nic, ip_address = start_network()
        benchmark.start()

        if RTSP_PORT == 554:
            rtsp_url = "rtsp://%s/%s" % (ip_address, RTSP_SESSION)
        else:
            rtsp_url = "rtsp://%s:%d/%s" % (
                ip_address,
                RTSP_PORT,
                RTSP_SESSION,
            )
        print("[%s] CANDIDATE RTSP + YOLO started" % CANDIDATE_ID)
        print("Open this URL on the tablet:")
        print(rtsp_url)
        print("Model:", benchmark.kmodel_path)
        if LOCAL_DISPLAY_ENABLED:
            print("LCD overlay: ST7701 %dx%d" % (LCD_WIDTH, LCD_HEIGHT))

        benchmark.run_forever()
    except KeyboardInterrupt:
        print("[%s] stopped by user" % CANDIDATE_ID)
    except BaseException as error:
        # CanMV V1.8-2-gdb23dc4 does not provide sys.print_exception().
        # Print a compact message, then re-raise so CanMV IDE shows the
        # original traceback instead of hiding it behind the error handler.
        print("[%s] runtime failure: %r" % (CANDIDATE_ID, error))
        raise
    finally:
        benchmark.stop()

        # On the current rt-smart firmware the WLAN interface is always active
        # and active(False) only prints a warning. STA can still disconnect.
        if nic is not None and NETWORK_MODE == "STA":
            try:
                nic.disconnect()
            except BaseException as error:
                print("STA disconnect warning:", error)

        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        print("[%s] cleanup complete" % CANDIDATE_ID)


if __name__ == "__main__":
    main()
