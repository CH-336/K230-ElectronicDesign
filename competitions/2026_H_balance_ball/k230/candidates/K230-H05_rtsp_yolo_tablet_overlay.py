"""
K230-H05 - RTSP + YOLO11 tablet-overlay candidate

Status: INITIAL HARDWARE TEST PASSED / WRITEBACK DROPS OBSERVED

The main loop runs YOLO11n and renders a box, pipe center line, and filtered
offset on the local LCD. Display WriteBack captures that final composed image;
a second H.264 encode sends it to the tablet by RTSP.

This is deliberately separate from H03/H04 because WriteBack composition and
software-fed encoding can affect latency and frame rate. It only measures the
ball; it never drives a stepper.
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


CANDIDATE_ID = "K230-H05"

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

# The RTSP frame is the display WriteBack result, not a direct sensor channel.
# Keep this equal to the 800x480 LCD composition so tablet and LCD annotations
# have exactly the same geometry.
VIDEO_WIDTH = 800
VIDEO_HEIGHT = 480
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
# H05 needs the final composed LCD output for Display WriteBack; use H03 when
# no LCD is connected, or H04 when only local overlay debugging is required.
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
        self.local_display_ready = False
        self.osd_img = None
        self.writeback_enabled = False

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

        if not LOCAL_DISPLAY_ENABLED:
            raise ValueError("H05 requires LOCAL_DISPLAY_ENABLED = True")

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

        # WriteBack returns the final display composition: camera picture plus
        # our ARGB OSD. Feed those frames to VENC in _stream_worker().
        if not Display.writeback(True):
            raise RuntimeError("Display WriteBack could not be enabled")
        self.writeback_enabled = True

        self.stream_thread_done = False
        self.stream_thread_running = True
        _thread.start_new_thread(self._stream_worker, ())

    def _stream_worker(self):
        stream_data = StreamData()
        try:
            while self.stream_thread_running:
                os.exitpoint()

                composed_frame = Display.writeback_dump(100)
                if not composed_frame:
                    continue

                # CanMV V1.8 on this board uses channel-auto-allocation for
                # Create/GetStream. The fallback keeps this candidate readable
                # with the older official SendFrame(channel, frame, timeout)
                # calling convention used by the WriteBack sample.
                try:
                    send_frame_result = self.encoder.SendFrame(
                        composed_frame,
                        -1,
                    )
                except TypeError:
                    try:
                        send_frame_result = self.encoder.SendFrame(
                            composed_frame,
                        )
                    except TypeError:
                        send_frame_result = self.encoder.SendFrame(
                            self.venc_chn,
                            composed_frame,
                            -1,
                        )
                if send_frame_result not in (0, None):
                    continue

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
                status = "OFFSET %+0.1fpx  CONF %.2f" % (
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
        last_confidence = 0.0
        last_detection_ms = None

        print("RTSP send mode:", RTSP_SEND_MODE)
        print(
            "AI coordinates: %dx%d, pipe center x=%.1f"
            % (AI_WIDTH, AI_HEIGHT, PIPE_CENTER_X)
        )
        print("RTSP overlay: box + center line + filtered OFFSET from WriteBack.")

        while True:
            os.exitpoint()

            if self.stream_thread_error is not None:
                raise RuntimeError(self.stream_thread_error)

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
                raw_offset_px = ball_center_x - PIPE_CENTER_X
                if filtered_offset_px is None:
                    filtered_offset_px = raw_offset_px
                else:
                    filtered_offset_px += OFFSET_FILTER_ALPHA * (
                        raw_offset_px - filtered_offset_px
                    )
                last_confidence = confidence
                last_detection_ms = now_ms

            if ai_frame_count % LCD_UPDATE_INTERVAL_FRAMES == 0:
                self._draw_local_debug(
                    detection,
                    filtered_offset_px,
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

        if self.writeback_enabled:
            try:
                if not Display.writeback(False):
                    print("Display WriteBack stop warning")
            except BaseException as error:
                print("Display WriteBack stop warning:", error)
            self.writeback_enabled = False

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
        print("[%s] CANDIDATE RTSP + YOLO + TABLET OVERLAY started" % CANDIDATE_ID)
        print("Open this URL on the tablet:")
        print(rtsp_url)
        print("Model:", benchmark.kmodel_path)
        if LOCAL_DISPLAY_ENABLED:
            print("LCD overlay: ST7701 %dx%d" % (LCD_WIDTH, LCD_HEIGHT))
        print("Tablet RTSP overlay: enabled through Display WriteBack")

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
