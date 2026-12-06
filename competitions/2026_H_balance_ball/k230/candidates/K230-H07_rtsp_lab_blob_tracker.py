"""
K230-H07 - RTSP + YOLO-guided LAB ROI tracker candidate

Status: CANDIDATE / NOT HARDWARE VERIFIED

The verified byte-mode RTSP path runs in a background thread while the main
loop alternates between YOLO11 re-acquisition and fast LAB blob tracking in a
small ROI. YOLO supplies the trusted ball box and automatically updates the LAB
threshold; LAB never acquires a target globally on its own.

The RTSP stream intentionally remains raw, so its decoder path stays comparable
to H04. This candidate only measures the ball; it does not drive a stepper.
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


CANDIDATE_ID = "K230-H07"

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

# Hybrid scheduling. At a 60 FPS camera source, every sixth frame gives YOLO
# roughly 10 trusted re-acquisitions per second while LAB handles intermediate
# frames. LAB failure immediately forces YOLO on the next loop.
YOLO_INTERVAL_FRAMES = 6
YOLO_REACQUIRE_AFTER_MS = 120
YOLO_THRESHOLD_MIN_CONFIDENCE = 0.80

# LAB is learned automatically from the inner portion of a trusted YOLO box.
# Margins deliberately widen the sampled percentile range to include modest
# highlights/shadows, but tracking remains constrained to a local search ROI.
LAB_PERCENTILE_LOW = 0.05
LAB_PERCENTILE_HIGH = 0.95
LAB_L_MARGIN = 8
LAB_AB_MARGIN = 6
LAB_THRESHOLD_ALPHA = 0.30
LAB_MIN_PIXELS = 8
LAB_MIN_AREA = 12
LAB_MERGE_MARGIN = 3
LAB_SEARCH_SCALE = 3.0
LAB_SEARCH_MIN_WIDTH = 80
LAB_SEARCH_MIN_HEIGHT = 60
LAB_MAX_CENTER_JUMP_PX = 45.0
LAB_MIN_AREA_RATIO = 0.20
LAB_MAX_AREA_RATIO = 3.00
LAB_MIN_ASPECT_RATIO = 0.45
LAB_MAX_ASPECT_RATIO = 2.20
LAB_CENTER_ALPHA = 0.60
YOLO_STATE_ALPHA = 0.75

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

        self.encoder_created = False
        self.encoder_started = False
        self.sensor_started = False
        self.rtsp_started = False

        self.stream_thread_running = False
        self.stream_thread_done = True
        self.stream_thread_error = None
        self.stream_frame_count = 0
        self.stream_byte_count = 0

        self.lab_threshold = None
        self.last_box = None
        self.last_center_x = None
        self.last_center_y = None
        self.last_trusted_area = None
        self.last_confidence = 0.0
        self.last_yolo_ms = None
        self.force_yolo = True
        self.active_mode = "INIT"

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

    @staticmethod
    def _clamp(value, minimum, maximum):
        if value < minimum:
            return minimum
        if value > maximum:
            return maximum
        return value

    def _learn_lab_from_yolo(self, rgb565_image, detection):
        x, y, width, height, confidence = detection
        if confidence < YOLO_THRESHOLD_MIN_CONFIDENCE:
            return False

        # Sample the inner 60% of the YOLO box to reduce pipe/background pixels.
        sample_x = int(x + width * 0.20)
        sample_y = int(y + height * 0.20)
        sample_w = max(4, int(width * 0.60))
        sample_h = max(4, int(height * 0.60))
        sample_x = int(self._clamp(sample_x, 0, AI_WIDTH - sample_w))
        sample_y = int(self._clamp(sample_y, 0, AI_HEIGHT - sample_h))

        histogram = rgb565_image.get_histogram(
            roi=(sample_x, sample_y, sample_w, sample_h)
        )
        low = histogram.get_percentile(LAB_PERCENTILE_LOW)
        high = histogram.get_percentile(LAB_PERCENTILE_HIGH)
        measured = (
            int(self._clamp(low.l_value() - LAB_L_MARGIN, 0, 100)),
            int(self._clamp(high.l_value() + LAB_L_MARGIN, 0, 100)),
            int(self._clamp(low.a_value() - LAB_AB_MARGIN, -128, 127)),
            int(self._clamp(high.a_value() + LAB_AB_MARGIN, -128, 127)),
            int(self._clamp(low.b_value() - LAB_AB_MARGIN, -128, 127)),
            int(self._clamp(high.b_value() + LAB_AB_MARGIN, -128, 127)),
        )
        del histogram

        if self.lab_threshold is None:
            self.lab_threshold = measured
        else:
            blended = []
            for index in range(6):
                blended.append(
                    int(
                        self.lab_threshold[index]
                        + LAB_THRESHOLD_ALPHA
                        * (measured[index] - self.lab_threshold[index])
                    )
                )
            self.lab_threshold = tuple(blended)

        measured_center_x = x + width / 2.0
        measured_center_y = y + height / 2.0
        if self.last_center_x is None:
            state_center_x = measured_center_x
            state_center_y = measured_center_y
            state_width = width
            state_height = height
        else:
            state_center_x = self.last_center_x + YOLO_STATE_ALPHA * (
                measured_center_x - self.last_center_x
            )
            state_center_y = self.last_center_y + YOLO_STATE_ALPHA * (
                measured_center_y - self.last_center_y
            )
            state_width = self.last_box[2] + YOLO_STATE_ALPHA * (
                width - self.last_box[2]
            )
            state_height = self.last_box[3] + YOLO_STATE_ALPHA * (
                height - self.last_box[3]
            )

        self.last_center_x = state_center_x
        self.last_center_y = state_center_y
        self.last_box = (
            state_center_x - state_width / 2.0,
            state_center_y - state_height / 2.0,
            state_width,
            state_height,
        )
        self.last_trusted_area = width * height
        self.last_confidence = confidence
        return True

    def _make_search_roi(self):
        if self.last_box is None:
            return None

        x, y, width, height = self.last_box
        center_x = self.last_center_x
        center_y = self.last_center_y
        search_width = max(LAB_SEARCH_MIN_WIDTH, int(width * LAB_SEARCH_SCALE))
        search_height = max(
            LAB_SEARCH_MIN_HEIGHT,
            int(height * LAB_SEARCH_SCALE),
        )
        search_width = min(search_width, AI_WIDTH)
        search_height = min(search_height, AI_HEIGHT)
        search_x = int(center_x - search_width / 2)
        search_y = int(center_y - search_height / 2)
        search_x = int(self._clamp(search_x, 0, AI_WIDTH - search_width))
        search_y = int(self._clamp(search_y, 0, AI_HEIGHT - search_height))
        return search_x, search_y, search_width, search_height

    def _track_lab(self, rgb565_image):
        if self.lab_threshold is None or self.last_box is None:
            return None

        search_roi = self._make_search_roi()
        blobs = rgb565_image.find_blobs(
            [self.lab_threshold],
            roi=search_roi,
            pixels_threshold=LAB_MIN_PIXELS,
            area_threshold=LAB_MIN_AREA,
            merge=True,
            margin=LAB_MERGE_MARGIN,
        )
        if not blobs:
            return None

        best_blob = None
        best_continuity_score = None
        for blob in blobs:
            blob_width = float(blob.w())
            blob_height = float(blob.h())
            if blob_height <= 0.0:
                continue
            aspect_ratio = blob_width / blob_height
            if (
                aspect_ratio < LAB_MIN_ASPECT_RATIO
                or aspect_ratio > LAB_MAX_ASPECT_RATIO
            ):
                continue

            blob_area = float(blob.area())
            area_ratio = 1.0
            if self.last_trusted_area is not None:
                area_ratio = blob_area / self.last_trusted_area
                if (
                    area_ratio < LAB_MIN_AREA_RATIO
                    or area_ratio > LAB_MAX_AREA_RATIO
                ):
                    continue

            delta_x = float(blob.cx()) - self.last_center_x
            delta_y = float(blob.cy()) - self.last_center_y
            distance_squared = delta_x * delta_x + delta_y * delta_y
            if distance_squared > LAB_MAX_CENTER_JUMP_PX ** 2:
                continue
            area_error = area_ratio - 1.0
            continuity_score = (
                distance_squared + area_error * area_error * 400.0
            )
            if (
                best_blob is None
                or continuity_score < best_continuity_score
            ):
                best_blob = blob
                best_continuity_score = continuity_score

        if best_blob is None:
            return None

        measured_center_x = float(best_blob.cx())
        measured_center_y = float(best_blob.cy())
        smoothed_center_x = self.last_center_x + LAB_CENTER_ALPHA * (
            measured_center_x - self.last_center_x
        )
        smoothed_center_y = self.last_center_y + LAB_CENTER_ALPHA * (
            measured_center_y - self.last_center_y
        )
        # Keep the YOLO-corrected box size during LAB frames. Reflective steel
        # often fragments into highlight blobs whose bounding size jumps even
        # when their centre is still useful.
        width = self.last_box[2]
        height = self.last_box[3]
        x = smoothed_center_x - width / 2.0
        y = smoothed_center_y - height / 2.0
        self.last_box = (
            float(x),
            float(y),
            float(width),
            float(height),
        )
        self.last_center_x = smoothed_center_x
        self.last_center_y = smoothed_center_y
        return (
            float(x),
            float(y),
            float(width),
            float(height),
            self.last_confidence,
        )

    def _draw_local_debug(
        self,
        detection,
        filtered_offset_px,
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

        if detection is not None:
            x, y, width, height, score = detection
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
            if age_ms > LOST_TARGET_MS:
                status = "BALL LOST %dms" % age_ms
            else:
                status = "%s %+0.1fpx C%.2f" % (
                    self.active_mode,
                    filtered_offset_px,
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
        hybrid_frame_count = 0
        report_frame_count = 0
        snapshot_time_us = 0
        yolo_time_us = 0
        lab_time_us = 0
        report_yolo_calls = 0
        report_lab_ops = 0
        gc_time_us = 0
        last_report_ms = time.ticks_ms()
        last_report_stream_frames = self.stream_frame_count
        last_report_stream_bytes = self.stream_byte_count

        raw_offset_px = None
        filtered_offset_px = None
        last_confidence = 0.0
        last_detection_ms = None

        print("RTSP send mode:", RTSP_SEND_MODE)
        print(
            "AI coordinates: %dx%d, pipe center x=%.1f"
            % (AI_WIDTH, AI_HEIGHT, PIPE_CENTER_X)
        )
        print(
            "Hybrid schedule: YOLO every %d frames; LAB only inside local ROI."
            % YOLO_INTERVAL_FRAMES
        )
        print("Raw RTSP has no detection overlay; use serial metrics.")

        while True:
            os.exitpoint()

            if self.stream_thread_error is not None:
                raise RuntimeError(self.stream_thread_error)

            snapshot_start_us = time.ticks_us()
            frame_image = self.sensor.snapshot(chn=CAM_CHN_ID_2)
            snapshot_time_us += time.ticks_diff(
                time.ticks_us(),
                snapshot_start_us,
            )

            now_ms = time.ticks_ms()
            yolo_due = (
                self.force_yolo
                or hybrid_frame_count % YOLO_INTERVAL_FRAMES == 0
            )
            if self.last_yolo_ms is None:
                yolo_due = True
            elif time.ticks_diff(
                now_ms,
                self.last_yolo_ms,
            ) >= YOLO_REACQUIRE_AFTER_MS:
                yolo_due = True

            detection = None
            if yolo_due:
                frame_array = frame_image.to_numpy_ref()
                yolo_start_us = time.ticks_us()
                result = self.yolo.run(frame_array)
                yolo_time_us += time.ticks_diff(
                    time.ticks_us(),
                    yolo_start_us,
                )
                report_yolo_calls += 1
                detection = self._select_detection(result)
                del result
                del frame_array

                self.last_yolo_ms = now_ms
                if detection is not None:
                    rgb565_image = frame_image.to_rgb565()
                    lab_start_us = time.ticks_us()
                    learned = self._learn_lab_from_yolo(
                        rgb565_image,
                        detection,
                    )
                    lab_time_us += time.ticks_diff(
                        time.ticks_us(),
                        lab_start_us,
                    )
                    report_lab_ops += 1
                    del rgb565_image
                    self.force_yolo = not learned
                    self.active_mode = "YOLO"
                    if learned:
                        detection = (
                            self.last_box[0],
                            self.last_box[1],
                            self.last_box[2],
                            self.last_box[3],
                            self.last_confidence,
                        )
                else:
                    self.force_yolo = True
                    self.active_mode = "YOLO LOST"
            else:
                rgb565_image = frame_image.to_rgb565()
                lab_start_us = time.ticks_us()
                detection = self._track_lab(rgb565_image)
                lab_time_us += time.ticks_diff(
                    time.ticks_us(),
                    lab_start_us,
                )
                report_lab_ops += 1
                del rgb565_image
                if detection is None:
                    self.force_yolo = True
                    self.active_mode = "LAB LOST"
                else:
                    self.active_mode = "LAB"

            now_ms = time.ticks_ms()
            if detection is not None:
                x, y, width, height, confidence = detection
                ball_center_x = x + width / 2.0
                raw_offset_px = ball_center_x - PIPE_CENTER_X
                if filtered_offset_px is None:
                    filtered_offset_px = raw_offset_px
                else:
                    filtered_offset_px += OFFSET_FILTER_ALPHA * (
                        raw_offset_px - filtered_offset_px
                    )
                last_confidence = confidence
                last_detection_ms = now_ms

            if hybrid_frame_count % LCD_UPDATE_INTERVAL_FRAMES == 0:
                self._draw_local_debug(
                    detection,
                    filtered_offset_px,
                    last_confidence,
                    last_detection_ms,
                    now_ms,
                )

            del frame_image

            hybrid_frame_count += 1
            report_frame_count += 1

            if hybrid_frame_count % GC_INTERVAL_FRAMES == 0:
                gc_start_us = time.ticks_us()
                gc.collect()
                gc_time_us += time.ticks_diff(time.ticks_us(), gc_start_us)

            report_elapsed_ms = time.ticks_diff(now_ms, last_report_ms)
            if report_elapsed_ms >= REPORT_INTERVAL_MS:
                hybrid_fps = report_frame_count * 1000.0 / report_elapsed_ms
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
                    gc_ms = gc_time_us / report_frame_count / 1000.0
                else:
                    snapshot_ms = 0.0
                    gc_ms = 0.0
                if report_yolo_calls > 0:
                    yolo_ms = (
                        yolo_time_us / report_yolo_calls / 1000.0
                    )
                else:
                    yolo_ms = 0.0
                if report_lab_ops > 0:
                    lab_ms = lab_time_us / report_lab_ops / 1000.0
                else:
                    lab_ms = 0.0

                if last_detection_ms is None:
                    ball_text = "ball=NOT_FOUND"
                else:
                    detection_age_ms = time.ticks_diff(
                        now_ms,
                        last_detection_ms,
                    )
                    if detection_age_ms > LOST_TARGET_MS:
                        ball_text = "ball=LOST age=%dms" % detection_age_ms
                    elif PIXELS_PER_CM > 0.0:
                        offset_cm = filtered_offset_px / PIXELS_PER_CM
                        ball_text = (
                            "offset=%.1fpx/%.2fcm conf=%.2f"
                            % (
                                filtered_offset_px,
                                offset_cm,
                                last_confidence,
                            )
                        )
                    else:
                        ball_text = (
                            "offset_raw=%.1fpx offset_filt=%.1fpx conf=%.2f"
                            % (
                                raw_offset_px,
                                filtered_offset_px,
                                last_confidence,
                            )
                        )

                print(
                    "[%s] HYBRID=%.1ffps snap=%.2fms yolo=%.2fms/%d "
                    "lab=%.2fms/%d mode=%s gc=%.2fms "
                    "RTSP=%.1ffps %.0fkbit/s %s"
                    % (
                        CANDIDATE_ID,
                        hybrid_fps,
                        snapshot_ms,
                        yolo_ms,
                        report_yolo_calls,
                        lab_ms,
                        report_lab_ops,
                        self.active_mode,
                        gc_ms,
                        stream_fps,
                        stream_kbps,
                        ball_text,
                    )
                )

                report_frame_count = 0
                snapshot_time_us = 0
                yolo_time_us = 0
                lab_time_us = 0
                report_yolo_calls = 0
                report_lab_ops = 0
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
        print("[%s] CANDIDATE RTSP + YOLO/LAB started" % CANDIDATE_ID)
        print("Open this URL on the tablet:")
        print(rtsp_url)
        print("Model:", benchmark.kmodel_path)
        print("LAB threshold is learned only from trusted YOLO boxes.")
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
