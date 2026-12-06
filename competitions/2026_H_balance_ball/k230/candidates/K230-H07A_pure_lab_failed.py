"""
K230-H07 - RTSP + LAB blob tracker candidate

Status: STOPPED / FAILED TO DETECT THE REAL STEEL BALL

This is an explicit experiment, separate from the YOLO candidates. It keeps
H04's byte-mode raw RTSP path, but uses RGB565 image.find_blobs() with a
calibrated LAB threshold to obtain a fast ball-centre measurement. It never
drives a motor and must not replace YOLO unless false positives and lost-target
behaviour are tested in the installed pipe scene.
"""

import os
import time
import gc
import uctypes
import network
import multimedia as mm
import _thread

from media.vencoder import *
from media.sensor import *
from media.media import *
from media.display import *
import image


CANDIDATE_ID = "K230-H07A"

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

# RGB565 is required by image.find_blobs(). The optical source on the current
# GC2093 setup reports 60 FPS, so any displayed tracker FPS above that must be
# treated as a loop-rate claim until frame freshness is independently verified.
TRACK_WIDTH = 640
TRACK_HEIGHT = 360

# Startup calibration: place only the ball inside this rectangle for about one
# second. The script learns a LAB range and prints it. Set AUTO_CALIBRATE=False
# and paste the printed values below once the threshold is known.
AUTO_CALIBRATE = True
CALIBRATION_FRAMES = 30
CALIBRATION_ROI = (300, 160, 40, 40)
LAB_THRESHOLD = (0, 100, -128, 127, -128, 127)
LAB_PERCENTILE_LOW = 0.05
LAB_PERCENTILE_HIGH = 0.95

# Blob acceptance must be tuned after seeing the installed pipe scene.
MIN_BLOB_PIXELS = 12
MIN_BLOB_AREA = 20
BLOB_MERGE_MARGIN = 4
MAX_TRACK_JUMP_PX = 150.0

# The user-provided YOLO demo used this ST7701 800x480 display configuration.
# Set to False if the LCD is physically disconnected while testing RTSP only.
LOCAL_DISPLAY_ENABLED = True
LCD_WIDTH = 800
LCD_HEIGHT = 480
LCD_UPDATE_INTERVAL_FRAMES = 1

# Mount the camera so the pipe center is close to this value, then replace it
# with the measured center pixel. Positive offset means the ball is to the
# right of the pipe center in the current image orientation.
PIPE_CENTER_X = TRACK_WIDTH / 2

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


class BallRtspLabTracker:
    def __init__(self):
        self.width = ALIGN_UP(VIDEO_WIDTH, 16)
        self.height = VIDEO_HEIGHT
        self.venc_chn = None

        self.sensor = None
        self.encoder = None
        self.link = None
        self.rtsp_server = None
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
        self.lab_threshold = LAB_THRESHOLD
        self.calibration_values = [0, 0, 0, 0, 0, 0]
        self.calibration_count = 0
        self.last_center_x = None
        self.last_center_y = None

    def start(self):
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
            width=TRACK_WIDTH,
            height=TRACK_HEIGHT,
            chn=CAM_CHN_ID_2,
        )
        self.sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_2)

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

    def _learn_lab_threshold(self, frame_image):
        histogram = frame_image.get_histogram(roi=CALIBRATION_ROI)
        low = histogram.get_percentile(LAB_PERCENTILE_LOW)
        high = histogram.get_percentile(LAB_PERCENTILE_HIGH)
        samples = (
            low.l_value(), high.l_value(),
            low.a_value(), high.a_value(),
            low.b_value(), high.b_value(),
        )
        for index in range(6):
            self.calibration_values[index] += samples[index]
        self.calibration_count += 1
        del histogram

        if self.calibration_count < CALIBRATION_FRAMES:
            return False

        learned = []
        for value in self.calibration_values:
            learned.append(int(value / self.calibration_count))
        self.lab_threshold = tuple(learned)
        print("[%s] LAB threshold learned: %s" % (
            CANDIDATE_ID,
            self.lab_threshold,
        ))
        print("Set AUTO_CALIBRATE = False and copy this value after validation.")
        return True

    def _select_blob(self, frame_image):
        blobs = frame_image.find_blobs(
            [self.lab_threshold],
            pixels_threshold=MIN_BLOB_PIXELS,
            area_threshold=MIN_BLOB_AREA,
            merge=True,
            margin=BLOB_MERGE_MARGIN,
        )
        if not blobs:
            return None

        best_blob = None
        best_score = None
        for blob in blobs:
            center_x = float(blob.cx())
            center_y = float(blob.cy())
            score = float(blob.pixels())
            if self.last_center_x is not None:
                delta_x = center_x - self.last_center_x
                delta_y = center_y - self.last_center_y
                distance_squared = delta_x * delta_x + delta_y * delta_y
                if distance_squared > MAX_TRACK_JUMP_PX * MAX_TRACK_JUMP_PX:
                    continue
                score -= distance_squared / MAX_TRACK_JUMP_PX

            if best_blob is None or score > best_score:
                best_blob = blob
                best_score = score

        if best_blob is None:
            return None

        x, y, width, height = best_blob.rect()
        center_x = float(best_blob.cx())
        center_y = float(best_blob.cy())
        self.last_center_x = center_x
        self.last_center_y = center_y
        return (
            float(x),
            float(y),
            float(width),
            float(height),
            float(best_blob.pixels()),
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
        center_x = int(PIPE_CENTER_X * LCD_WIDTH / TRACK_WIDTH)
        self.osd_img.draw_line(
            center_x,
            0,
            center_x,
            LCD_HEIGHT - 1,
            color=(255, 255, 255, 0),
            thickness=2,
        )

        calibrating = (
            AUTO_CALIBRATE
            and self.calibration_count < CALIBRATION_FRAMES
        )
        if calibrating:
            roi_x, roi_y, roi_w, roi_h = CALIBRATION_ROI
            self.osd_img.draw_rectangle(
                int(roi_x * LCD_WIDTH / TRACK_WIDTH),
                int(roi_y * LCD_HEIGHT / TRACK_HEIGHT),
                int(roi_w * LCD_WIDTH / TRACK_WIDTH),
                int(roi_h * LCD_HEIGHT / TRACK_HEIGHT),
                color=(255, 255, 255, 0),
                thickness=2,
            )

        if detection is not None:
            x, y, width, height, score = detection
            draw_x = int(x * LCD_WIDTH / TRACK_WIDTH)
            draw_y = int(y * LCD_HEIGHT / TRACK_HEIGHT)
            draw_w = int(width * LCD_WIDTH / TRACK_WIDTH)
            draw_h = int(height * LCD_HEIGHT / TRACK_HEIGHT)
            self.osd_img.draw_rectangle(
                draw_x,
                draw_y,
                draw_w,
                draw_h,
                color=(255, 0, 255, 0),
                thickness=3,
            )

        if calibrating:
            status = "CAL %d/%d" % (
                self.calibration_count,
                CALIBRATION_FRAMES,
            )
        elif last_detection_ms is None:
            status = "BALL NOT FOUND"
        else:
            age_ms = time.ticks_diff(now_ms, last_detection_ms)
            if age_ms > LOST_TARGET_MS:
                status = "BALL LOST %dms" % age_ms
            else:
                status = "OFFSET %+0.1fpx  PIX %d" % (
                    filtered_offset_px,
                    int(confidence),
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
        track_frame_count = 0
        report_frame_count = 0
        snapshot_time_us = 0
        blob_time_us = 0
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
            "LAB coordinates: %dx%d, pipe center x=%.1f"
            % (TRACK_WIDTH, TRACK_HEIGHT, PIPE_CENTER_X)
        )
        if AUTO_CALIBRATE:
            print("Place only the ball inside CALIBRATION_ROI:", CALIBRATION_ROI)
        else:
            print("LAB threshold:", self.lab_threshold)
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

            blob_start_us = time.ticks_us()
            if AUTO_CALIBRATE and self.calibration_count < CALIBRATION_FRAMES:
                calibration_complete = self._learn_lab_threshold(frame_image)
                detection = None
                if calibration_complete:
                    print("[%s] LAB tracking started" % CANDIDATE_ID)
            else:
                detection = self._select_blob(frame_image)
            blob_time_us += time.ticks_diff(
                time.ticks_us(),
                blob_start_us,
            )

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

            if track_frame_count % LCD_UPDATE_INTERVAL_FRAMES == 0:
                self._draw_local_debug(
                    detection,
                    filtered_offset_px,
                    last_confidence,
                    last_detection_ms,
                    now_ms,
                )

            del frame_image

            track_frame_count += 1
            report_frame_count += 1

            if track_frame_count % GC_INTERVAL_FRAMES == 0:
                gc_start_us = time.ticks_us()
                gc.collect()
                gc_time_us += time.ticks_diff(time.ticks_us(), gc_start_us)

            report_elapsed_ms = time.ticks_diff(now_ms, last_report_ms)
            if report_elapsed_ms >= REPORT_INTERVAL_MS:
                track_fps = report_frame_count * 1000.0 / report_elapsed_ms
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
                    blob_ms = (
                        blob_time_us / report_frame_count / 1000.0
                    )
                    gc_ms = gc_time_us / report_frame_count / 1000.0
                else:
                    snapshot_ms = 0.0
                    blob_ms = 0.0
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
                            "offset=%.1fpx/%.2fcm pixels=%d"
                            % (
                                filtered_offset_px,
                                offset_cm,
                                int(last_confidence),
                            )
                        )
                    else:
                        ball_text = (
                            "offset_raw=%.1fpx offset_filt=%.1fpx pixels=%d"
                            % (
                                raw_offset_px,
                                filtered_offset_px,
                                int(last_confidence),
                            )
                        )

                print(
                    "[%s] LAB=%.1ffps snap=%.2fms blob=%.2fms gc=%.2fms "
                    "RTSP=%.1ffps %.0fkbit/s %s"
                    % (
                        CANDIDATE_ID,
                        track_fps,
                        snapshot_ms,
                        blob_ms,
                        gc_ms,
                        stream_fps,
                        stream_kbps,
                        ball_text,
                    )
                )

                report_frame_count = 0
                snapshot_time_us = 0
                blob_time_us = 0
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
    benchmark = BallRtspLabTracker()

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
        print("[%s] CANDIDATE RTSP + LAB started" % CANDIDATE_ID)
        print("Open this URL on the tablet:")
        print(rtsp_url)
        print("LAB threshold mode:", "auto" if AUTO_CALIBRATE else "manual")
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
