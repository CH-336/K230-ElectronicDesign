"""
K230-H08O - offline H08M calibration plus independent-channel raw RTSP

Status: CANDIDATE / H08I vision and UART2 chain hardware-tested /
H08O offline-start revision host-syntax-tested only

The full 640x360 display, 320x96 fixed-ROI model, UART pins and protocol are
preserved. Channel 2 keeps H08M's 640x360 same-frame display, ROI inference,
bilateral calibration and UART2 output. Independent channel 0 supplies a raw
960x540 H.264 RTSP stream, so video encoding does not consume the annotated
AI frame. The detected ball-centre offset is transmitted over UART2 as ASCII:

    valid:       $B,+03.42# or $B,-03.42#
    target lost: $N#

Left is negative and right is positive. There is no prediction or filtering.
"""

import os
import time
import gc
import math
import uctypes
import network
import multimedia as mm
import _thread

import nncase_runtime as nn
import ulab.numpy as np

from machine import FPIOA, UART
from libs.YOLO import YOLO11
from libs.AI2D import Ai2d
from media.sensor import *
from media.display import *
from media.media import *
from media.vencoder import *


CANDIDATE_ID = "K230-H08O"
BUILD_TAG = "H08O-I1"

# Offline /sdcard/main.py starts before the external camera, display and Wi-Fi
# hardware reach the same ready state as a manual IDE run. H06 and H02 testing
# established that an interruptible three-second settle wait avoids this race.
BOOT_START_DELAY_MS = 3000

# Use the same direct K230 access point and short RTSP URL as the earlier
# hardware-tested H01/H03/H04 path.
NETWORK_MODE = "AP"
AP_SSID = "CHANGE_ME_SSID"
AP_PASSWORD = "CHANGE_ME_PASSWORD"
STA_SSID = "CHANGE_ME"
STA_PASSWORD = "CHANGE_ME"
NETWORK_TIMEOUT_S = 15

RTSP_PORT = 554
RTSP_SESSION = "a"

# qHD is visibly clearer than the previously verified 640x360 fallback while
# remaining well below 720p load. It runs on channel 0; AI/UART stay on channel
# 2 at 640x360. The stream is raw by design and has no detection overlay.
VIDEO_WIDTH = 960
VIDEO_HEIGHT = 540
VIDEO_BIT_RATE_KBPS = 1600
VIDEO_FPS = 25
VIDEO_GOP = 10
VENC_BUFFER_COUNT = 8

KMODEL_SEARCH_PATHS = (
    "/sdcard/steel_ball_roi_320x96.kmodel",
    "/sdcard/stellball_roi/steel_ball_yolo11n_roi_uint8_320x96.kmodel",
)

LABELS = {0: "steel_ball"}
MODEL_INPUT_SIZE = [320, 96]
CONFIDENCE_THRESHOLD = 0.40
NMS_THRESHOLD = 0.45
MAX_BOXES_NUM = 5

FRAME_WIDTH = 640
FRAME_HEIGHT = 360

ROI_X = 0
ROI_Y = 144
ROI_WIDTH = 640
ROI_HEIGHT = 192

# Align the real 25 cm pipe ends with these two cyan vertical markers.
# Screen x=320 remains the mandatory 0 cm reference.
PIPE_LEFT_X = 20
PIPE_CENTER_X = FRAME_WIDTH // 2
PIPE_RIGHT_X = 620
PIPE_HALF_LENGTH_CM = 12.5

# Left-side projective model. The user measured a 2.29 degree pipe yaw and
# observed that camera obliquity approximately doubles its effect on the left
# while the right-side effects cancel. The resulting 4.58 degree model maps:
#   H08I -3.96 -> H08L -4.02 cm  (physical -4.10 cm)
#   H08I -7.20 -> H08L -7.38 cm  (physical -7.45 cm)
#   H08I -9.60 -> H08L -9.93 cm  (physical -10.00 cm)
# The remaining errors are 0.068...0.085 cm in the user's measurements.
CAMERA_TO_PIPE_CM = 23.2
PIPE_YAW_DEG = 2.29
LEFT_ANGLE_MULTIPLIER = 2.0
LEFT_EFFECTIVE_YAW_DEG = PIPE_YAW_DEG * LEFT_ANGLE_MULTIPLIER
LEFT_PERSPECTIVE_SIN = math.sin(
    LEFT_EFFECTIVE_YAW_DEG * math.pi / 180.0
)

# Right-side calibration measured after the pipe/camera structure was locked.
# Values are (H08L nominal reading -> physical ruler position), in cm.
# The two near-1 cm readings 0.75->0.95 and 0.83->1.00 are averaged into one
# anchor to avoid a short, jitter-amplifying segment near the centre.
RIGHT_NOMINAL_CM = (
    0.0,
    0.79,
    1.79,
    2.75,
    3.75,
    4.75,
    5.67,
    6.80,
    7.65,
    8.70,
    9.60,
    10.77,
    11.90,
    12.50,
)
RIGHT_PHYSICAL_CM = (
    0.0,
    0.975,
    2.0,
    3.0,
    4.0,
    5.0,
    6.0,
    7.1,
    8.0,
    9.0,
    10.0,
    11.0,
    12.0,
    12.5,
)

# Ruler placement. Integer ticks are spaced every 1 cm from screen centre;
# the physical endpoint markers are separately labelled +/-12.5 cm.
RULER_Y = ROI_Y + 20
RULER_MINOR_HALF_HEIGHT = 4
RULER_MAJOR_HALF_HEIGHT = 8

LCD_WIDTH = 800
LCD_HEIGHT = 480
DISPLAY_X = (LCD_WIDTH - FRAME_WIDTH) // 2
DISPLAY_Y = (LCD_HEIGHT - FRAME_HEIGHT) // 2
# Mirror the same ST7701 frame into CanMV IDE for computer-side observation.
# This does not change detection or UART values, but its FPS cost must be
# measured on hardware before centre-hold tuning.
IDE_MIRROR_ENABLED = False

# Board-side UART2 mapping used by this workspace and the local CanMV example.
UART_TX_PIN = 11
UART_RX_PIN = 12
UART_BAUDRATE = 115200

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
            raise ValueError("set STA_SSID and STA_PASSWORD for STA mode")
        nic = network.WLAN(network.STA_IF)
        nic.active(True)
        nic.connect(STA_SSID, STA_PASSWORD)
        start_ms = time.ticks_ms()
        while not nic.isconnected():
            if time.ticks_diff(
                time.ticks_ms(),
                start_ms,
            ) >= NETWORK_TIMEOUT_S * 1000:
                raise RuntimeError("Wi-Fi STA connection timed out")
            os.exitpoint()
            time.sleep_ms(100)
        ip_address = wait_for_ip(nic, NETWORK_TIMEOUT_S)
        print("[%s] Wi-Fi STA connected" % CANDIDATE_ID)
        print("NETWORK:", nic.ifconfig())
        return nic, ip_address

    raise ValueError("NETWORK_MODE must be 'AP' or 'STA'")


class RawRtspTransport:
    def __init__(self):
        self.width = ALIGN_UP(VIDEO_WIDTH, 16)
        self.height = VIDEO_HEIGHT
        self.encoder = None
        self.link = None
        self.rtsp_server = None
        self.venc_chn = None
        self.encoder_created = False
        self.encoder_started = False
        self.rtsp_started = False
        self.thread_running = False
        self.thread_done = True
        self.thread_error = None
        self.stream_frame_count = 0
        self.stream_byte_count = 0

    def configure(self, sensor):
        sensor.set_framesize(
            width=self.width,
            height=self.height,
            chn=CAM_CHN_ID_0,
            alignment=12,
        )
        sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)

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
            sensor.bind_info(chn=CAM_CHN_ID_0)["src"],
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

    def start_worker(self):
        self.thread_done = False
        self.thread_running = True
        _thread.start_new_thread(self._stream_worker, ())

    def _stream_worker(self):
        stream_data = StreamData()
        try:
            while self.thread_running:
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
            self.thread_error = repr(error)
            print("[%s] RTSP worker failure: %r" % (CANDIDATE_ID, error))
        finally:
            self.thread_running = False
            self.thread_done = True

    def stop_worker(self):
        self.thread_running = False
        if not self.thread_done:
            wait_start_ms = time.ticks_ms()
            while not self.thread_done:
                if time.ticks_diff(
                    time.ticks_ms(),
                    wait_start_ms,
                ) >= 1500:
                    print("RTSP worker stop timeout")
                    break
                time.sleep_ms(20)

    def stop_transport(self):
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
        if self.rtsp_started:
            try:
                self.rtsp_server.rtspserver_stop()
                self.rtsp_server.rtspserver_deinit()
            except BaseException as error:
                print("RTSP stop warning:", error)
            self.rtsp_started = False


def resolve_kmodel_path():
    for path in KMODEL_SEARCH_PATHS:
        try:
            os.stat(path)
            print("[%s] model found: %s" % (CANDIDATE_ID, path))
            return path
        except OSError:
            pass

    print("[%s] ROI model not found on SD card." % CANDIDATE_ID)
    print("Upload the KModel to ONE of these paths:")
    for path in KMODEL_SEARCH_PATHS:
        print(" ", path)
    raise OSError("ROI KModel missing on K230 SD card")


def validate_geometry():
    if not (
        0 <= PIPE_LEFT_X
        < PIPE_CENTER_X
        < PIPE_RIGHT_X
        < FRAME_WIDTH
    ):
        raise ValueError("pipe markers must satisfy left < center < right")
    if PIPE_CENTER_X != FRAME_WIDTH // 2:
        raise ValueError("PIPE_CENTER_X must remain at screen centre")
    if (
        ROI_X < 0
        or ROI_Y < 0
        or ROI_X + ROI_WIDTH > FRAME_WIDTH
        or ROI_Y + ROI_HEIGHT > FRAME_HEIGHT
    ):
        raise ValueError("ROI lies outside the camera frame")
    if CAMERA_TO_PIPE_CM <= 0.0:
        raise ValueError("camera distance must be positive")
    left_denominator = (
        CAMERA_TO_PIPE_CM
        - PIPE_HALF_LENGTH_CM * LEFT_PERSPECTIVE_SIN
    )
    if left_denominator <= 0.0:
        raise ValueError("left projective denominator is not positive")
    if len(RIGHT_NOMINAL_CM) != len(RIGHT_PHYSICAL_CM):
        raise ValueError("right calibration table lengths differ")
    for index in range(1, len(RIGHT_NOMINAL_CM)):
        if RIGHT_NOMINAL_CM[index] <= RIGHT_NOMINAL_CM[index - 1]:
            raise ValueError("right nominal calibration is not increasing")
        if RIGHT_PHYSICAL_CM[index] <= RIGHT_PHYSICAL_CM[index - 1]:
            raise ValueError("right physical calibration is not increasing")


def configure_uart():
    fpioa = FPIOA()
    fpioa.set_function(
        UART_TX_PIN,
        fpioa.UART2_TXD,
        ie=1,
        oe=1,
    )
    fpioa.set_function(
        UART_RX_PIN,
        fpioa.UART2_RXD,
        ie=1,
        oe=1,
    )
    uart = UART(
        UART.UART2,
        baudrate=UART_BAUDRATE,
        bits=UART.EIGHTBITS,
        parity=UART.PARITY_NONE,
        stop=UART.STOPBITS_ONE,
    )
    return fpioa, uart


def configure_packed_rgb_roi_preprocess(yolo):
    del yolo.ai2d
    yolo.ai2d = Ai2d(yolo.debug_mode)
    yolo.ai2d.set_ai2d_dtype(
        nn.ai2d_format.RGB_packed,
        nn.ai2d_format.NCHW_FMT,
        np.uint8,
        np.uint8,
    )
    yolo.scale = MODEL_INPUT_SIZE[0] / ROI_WIDTH
    yolo.ai2d.crop(
        ROI_X,
        ROI_Y,
        ROI_WIDTH,
        ROI_HEIGHT,
    )
    yolo.ai2d.resize(
        nn.interp_method.tf_bilinear,
        nn.interp_mode.half_pixel,
    )
    yolo.ai2d.build(
        [1, FRAME_HEIGHT, FRAME_WIDTH, 3],
        [1, 3, MODEL_INPUT_SIZE[1], MODEL_INPUT_SIZE[0]],
    )


def select_best_detection(result):
    if not result or not result[0]:
        return None

    boxes = result[0]
    class_ids = result[1]
    scores = result[2]
    best_index = -1
    best_score = -1.0

    for index in range(len(boxes)):
        box = boxes[index]
        center_x = float(box[0]) + float(box[2]) * 0.5 + ROI_X
        if center_x < PIPE_LEFT_X or center_x > PIPE_RIGHT_X:
            continue
        if scores[index] > best_score:
            best_index = index
            best_score = scores[index]

    if best_index < 0:
        return None

    box = boxes[best_index]
    return (
        int(round(box[0])) + ROI_X,
        int(round(box[1])) + ROI_Y,
        int(round(box[2])),
        int(round(box[3])),
        int(class_ids[best_index]),
        float(best_score),
    )


def x_to_nominal_cm(center_x):
    # Piecewise endpoint calibration preserves screen centre as exactly zero
    # even if the left and right endpoint spans differ slightly.
    if center_x <= PIPE_CENTER_X:
        span_px = PIPE_CENTER_X - PIPE_LEFT_X
        return (
            (center_x - PIPE_CENTER_X)
            * PIPE_HALF_LENGTH_CM
            / span_px
        )

    span_px = PIPE_RIGHT_X - PIPE_CENTER_X
    return (
        (center_x - PIPE_CENTER_X)
        * PIPE_HALF_LENGTH_CM
        / span_px
    )


def nominal_cm_to_x(nominal_cm):
    if nominal_cm <= 0.0:
        span_px = PIPE_CENTER_X - PIPE_LEFT_X
    else:
        span_px = PIPE_RIGHT_X - PIPE_CENTER_X
    return int(
        round(
            PIPE_CENTER_X
            + nominal_cm * span_px / PIPE_HALF_LENGTH_CM
        )
    )


def interpolate_monotonic(value, input_points, output_points):
    if value <= input_points[0]:
        return output_points[0]
    if value >= input_points[-1]:
        return output_points[-1]

    for index in range(1, len(input_points)):
        upper_input = input_points[index]
        if value <= upper_input:
            lower_input = input_points[index - 1]
            fraction = (
                (value - lower_input)
                / (upper_input - lower_input)
            )
            return (
                output_points[index - 1]
                + fraction
                * (output_points[index] - output_points[index - 1])
            )
    return output_points[-1]


def nominal_to_physical_cm(nominal_cm):
    if nominal_cm >= 0.0:
        return interpolate_monotonic(
            nominal_cm,
            RIGHT_NOMINAL_CM,
            RIGHT_PHYSICAL_CM,
        )

    denominator = (
        CAMERA_TO_PIPE_CM
        + nominal_cm * LEFT_PERSPECTIVE_SIN
    )
    if denominator <= 0.0:
        return -PIPE_HALF_LENGTH_CM

    physical_cm = (
        nominal_cm * CAMERA_TO_PIPE_CM / denominator
    )
    if physical_cm < -PIPE_HALF_LENGTH_CM:
        return -PIPE_HALF_LENGTH_CM
    return physical_cm


def physical_to_nominal_cm(physical_cm):
    # Inverse of nominal_to_physical_cm, used to draw corrected ruler ticks.
    if physical_cm >= 0.0:
        return interpolate_monotonic(
            physical_cm,
            RIGHT_PHYSICAL_CM,
            RIGHT_NOMINAL_CM,
        )

    denominator = (
        CAMERA_TO_PIPE_CM
        - physical_cm * LEFT_PERSPECTIVE_SIN
    )
    if denominator <= 0.0:
        return -PIPE_HALF_LENGTH_CM
    return physical_cm * CAMERA_TO_PIPE_CM / denominator


def x_to_offset_cm(center_x):
    return nominal_to_physical_cm(x_to_nominal_cm(center_x))


def offset_cm_to_x(offset_cm):
    return nominal_cm_to_x(physical_to_nominal_cm(offset_cm))


def detection_measurement(detection):
    if detection is None:
        return None

    x, y, width, height, unused_class_id, score = detection
    center_x = float(x) + float(width) * 0.5
    center_y = float(y) + float(height) * 0.5
    if center_x < PIPE_LEFT_X or center_x > PIPE_RIGHT_X:
        return None

    offset_cm = x_to_offset_cm(center_x)
    if -0.005 < offset_cm < 0.005:
        offset_cm = 0.0
    return center_x, center_y, offset_cm, score


def format_ball_frame(offset_cm):
    sign = "+"
    magnitude = offset_cm
    if offset_cm < 0.0:
        sign = "-"
        magnitude = -offset_cm
    return ("$B,%s%05.2f#" % (sign, magnitude)).encode("utf-8")


def draw_ruler(frame_image):
    ruler_color = (0, 255, 255)
    centre_color = (0, 255, 0)
    ruler_left_x = offset_cm_to_x(-PIPE_HALF_LENGTH_CM)
    ruler_right_x = offset_cm_to_x(PIPE_HALF_LENGTH_CM)

    frame_image.draw_line(
        ruler_left_x,
        RULER_Y,
        ruler_right_x,
        RULER_Y,
        color=ruler_color,
        thickness=1,
    )

    # One tick per integer centimetre, centred on 0. Endpoints are half marks.
    for offset_int in range(-12, 13):
        tick_x = offset_cm_to_x(float(offset_int))
        if offset_int == 0:
            half_height = RULER_MAJOR_HALF_HEIGHT + 3
            tick_color = centre_color
            thickness = 2
        elif offset_int % 5 == 0:
            half_height = RULER_MAJOR_HALF_HEIGHT
            tick_color = ruler_color
            thickness = 2
        else:
            half_height = RULER_MINOR_HALF_HEIGHT
            tick_color = ruler_color
            thickness = 1
        frame_image.draw_line(
            tick_x,
            RULER_Y - half_height,
            tick_x,
            RULER_Y + half_height,
            color=tick_color,
            thickness=thickness,
        )

    frame_image.draw_line(
        ruler_left_x,
        RULER_Y - 12,
        ruler_left_x,
        RULER_Y + 12,
        color=ruler_color,
        thickness=2,
    )
    frame_image.draw_line(
        ruler_right_x,
        RULER_Y - 12,
        ruler_right_x,
        RULER_Y + 12,
        color=ruler_color,
        thickness=2,
    )
    frame_image.draw_line(
        PIPE_CENTER_X,
        ROI_Y,
        PIPE_CENTER_X,
        ROI_Y + ROI_HEIGHT - 1,
        color=centre_color,
        thickness=2,
    )

    # Keep text calls sparse so the ruler does not consume the H08G speed gain.
    frame_image.draw_string_advanced(
        ruler_left_x,
        RULER_Y + 13,
        16,
        "-12.5",
        color=ruler_color,
    )
    frame_image.draw_string_advanced(
        PIPE_CENTER_X - 6,
        RULER_Y + 13,
        16,
        "0",
        color=centre_color,
    )
    frame_image.draw_string_advanced(
        ruler_right_x - 43,
        RULER_Y + 13,
        16,
        "+12.5",
        color=ruler_color,
    )


def draw_measurement(frame_image, detection, measurement):
    frame_image.draw_rectangle(
        ROI_X,
        ROI_Y,
        ROI_WIDTH,
        ROI_HEIGHT,
        color=(0, 255, 0),
        thickness=1,
    )
    draw_ruler(frame_image)

    if detection is None or measurement is None:
        frame_image.draw_string_advanced(
            5,
            32,
            20,
            "BALL NOT FOUND  TX:$N#",
            color=(255, 255, 0),
        )
        return

    x, y, width, height, class_id, score = detection
    center_x, center_y, offset_cm, unused_score = measurement
    frame_image.draw_rectangle(
        x,
        y,
        width,
        height,
        color=(255, 0, 0),
        thickness=3,
    )
    frame_image.draw_cross(
        int(round(center_x)),
        int(round(center_y)),
        color=(255, 255, 0),
        size=10,
        thickness=3,
    )
    frame_image.draw_string_advanced(
        5,
        32,
        20,
        "BALL %+.2fcm  conf=%.2f" % (offset_cm, score),
        color=(255, 255, 0),
    )
    frame_image.draw_string_advanced(
        x,
        y - 22 if y >= 24 else y + height + 2,
        18,
        LABELS[class_id],
        color=(255, 0, 0),
    )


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

    sensor = None
    yolo = None
    uart = None
    fpioa = None
    nic = None
    ip_address = None
    rtsp = None
    sensor_started = False
    display_started = False
    display_history = []

    try:
        validate_geometry()
        kmodel_path = resolve_kmodel_path()
        fpioa, uart = configure_uart()
        # On startup, tell the controller that no valid position exists yet.
        uart.write(b"$N#$N#$N#")
        nic, ip_address = start_network()

        sensor = Sensor()
        sensor.reset()

        Display.init(
            Display.ST7701,
            width=LCD_WIDTH,
            height=LCD_HEIGHT,
            osd_num=1,
            to_ide=IDE_MIRROR_ENABLED,
        )
        display_started = True

        sensor.set_framesize(
            width=FRAME_WIDTH,
            height=FRAME_HEIGHT,
            chn=CAM_CHN_ID_2,
        )
        sensor.set_pixformat(Sensor.RGB888, chn=CAM_CHN_ID_2)

        rtsp = RawRtspTransport()
        rtsp.configure(sensor)

        yolo = YOLO11(
            task_type="detect",
            mode="video",
            kmodel_path=kmodel_path,
            labels=LABELS,
            rgb888p_size=[ROI_WIDTH, ROI_HEIGHT],
            model_input_size=MODEL_INPUT_SIZE,
            display_size=[ROI_WIDTH, ROI_HEIGHT],
            conf_thresh=CONFIDENCE_THRESHOLD,
            nms_thresh=NMS_THRESHOLD,
            max_boxes_num=MAX_BOXES_NUM,
            debug_mode=0,
        )
        configure_packed_rgb_roi_preprocess(yolo)

        sensor.run()
        sensor_started = True
        rtsp.start_worker()

        total_frame_count = 0
        report_frame_count = 0
        inference_time_us = 0
        display_time_us = 0
        uart_time_us = 0
        last_report_ms = time.ticks_ms()
        shown_fps = 0.0
        shown_inference_ms = 0.0
        shown_rtsp_fps = 0.0
        shown_rtsp_kbps = 0.0
        last_rtsp_frame_count = 0
        last_rtsp_byte_count = 0
        last_measurement = None
        last_uart_frame = b"$N#"

        print("[%s] ruler and UART position candidate started" % CANDIDATE_ID)
        print("Build:", BUILD_TAG, "IDE mirror:", IDE_MIRROR_ENABLED)
        print("Model:", kmodel_path)
        if RTSP_PORT == 554:
            rtsp_url = "rtsp://%s/%s" % (ip_address, RTSP_SESSION)
        else:
            rtsp_url = "rtsp://%s:%d/%s" % (
                ip_address,
                RTSP_PORT,
                RTSP_SESSION,
            )
        print(
            "RTSP raw channel0: %dx%d %dfps %dkbit/s"
            % (
                VIDEO_WIDTH,
                VIDEO_HEIGHT,
                VIDEO_FPS,
                VIDEO_BIT_RATE_KBPS,
            )
        )
        print("RTSP URL:", rtsp_url)
        print(
            "RGB=%dx%d ROI=(%d,%d,%d,%d) model=%dx%d"
            % (
                FRAME_WIDTH,
                FRAME_HEIGHT,
                ROI_X,
                ROI_Y,
                ROI_WIDTH,
                ROI_HEIGHT,
                MODEL_INPUT_SIZE[0],
                MODEL_INPUT_SIZE[1],
            )
        )
        print(
            "geometry ruler: raw-left=%d corrected-left=%d "
            "center=%d right=%d angle=%.2fdeg"
            % (
                PIPE_LEFT_X,
                offset_cm_to_x(-PIPE_HALF_LENGTH_CM),
                PIPE_CENTER_X,
                PIPE_RIGHT_X,
                LEFT_EFFECTIVE_YAW_DEG,
            )
        )
        print(
            "UART2: TX=IO%d RX=IO%d %d 8N1"
            % (UART_TX_PIN, UART_RX_PIN, UART_BAUDRATE)
        )
        print("protocol: valid=$B,+03.42# / $B,-03.42# lost=$N#")

        while True:
            os.exitpoint()

            frame_image = sensor.snapshot(chn=CAM_CHN_ID_2)
            frame_array = frame_image.to_numpy_ref()
            inference_array = frame_array.reshape(
                (1, FRAME_HEIGHT, FRAME_WIDTH, 3)
            )

            inference_start_us = time.ticks_us()
            result = yolo.run(inference_array)
            inference_time_us += time.ticks_diff(
                time.ticks_us(),
                inference_start_us,
            )
            detection = select_best_detection(result)
            last_measurement = detection_measurement(detection)

            if last_measurement is None:
                last_uart_frame = b"$N#"
            else:
                last_uart_frame = format_ball_frame(last_measurement[2])

            uart_start_us = time.ticks_us()
            uart.write(last_uart_frame)
            uart_time_us += time.ticks_diff(
                time.ticks_us(),
                uart_start_us,
            )

            display_start_us = time.ticks_us()
            draw_measurement(frame_image, detection, last_measurement)
            frame_image.draw_string_advanced(
                5,
                5,
                20,
                "%s AI %.1f  RTSP %.1f"
                % (BUILD_TAG, shown_fps, shown_rtsp_fps),
                color=(0, 255, 0),
            )
            Display.show_image(
                frame_image,
                DISPLAY_X,
                DISPLAY_Y,
                Display.LAYER_OSD1,
            )
            display_time_us += time.ticks_diff(
                time.ticks_us(),
                display_start_us,
            )

            display_history.append(frame_image)
            if len(display_history) > 2:
                old_display_image = display_history.pop(0)
                del old_display_image

            del result
            del inference_array
            del frame_array

            total_frame_count += 1
            report_frame_count += 1

            if total_frame_count % GC_INTERVAL_FRAMES == 0:
                gc.collect()

            now_ms = time.ticks_ms()
            elapsed_ms = time.ticks_diff(now_ms, last_report_ms)
            if elapsed_ms >= REPORT_INTERVAL_MS:
                shown_fps = report_frame_count * 1000.0 / elapsed_ms
                if report_frame_count > 0:
                    shown_inference_ms = (
                        inference_time_us / report_frame_count / 1000.0
                    )
                    shown_display_ms = (
                        display_time_us / report_frame_count / 1000.0
                    )
                    shown_uart_ms = (
                        uart_time_us / report_frame_count / 1000.0
                    )
                else:
                    shown_inference_ms = 0.0
                    shown_display_ms = 0.0
                    shown_uart_ms = 0.0

                rtsp_frames = (
                    rtsp.stream_frame_count - last_rtsp_frame_count
                )
                rtsp_bytes = (
                    rtsp.stream_byte_count - last_rtsp_byte_count
                )
                shown_rtsp_fps = rtsp_frames * 1000.0 / elapsed_ms
                shown_rtsp_kbps = rtsp_bytes * 8.0 / elapsed_ms

                if last_measurement is None:
                    measurement_text = "lost TX=$N#"
                else:
                    measurement_text = "offset=%+.2fcm TX=%s" % (
                        last_measurement[2],
                        last_uart_frame.decode("utf-8"),
                    )

                print(
                    "[%s] FPS=%.1f infer=%.2fms display=%.2fms "
                    "uart=%.3fms RTSP=%.1ffps %.0fkbit/s %s"
                    % (
                        CANDIDATE_ID,
                        shown_fps,
                        shown_inference_ms,
                        shown_display_ms,
                        shown_uart_ms,
                        shown_rtsp_fps,
                        shown_rtsp_kbps,
                        measurement_text,
                    )
                )
                if rtsp.thread_error is not None:
                    print("RTSP auxiliary error:", rtsp.thread_error)
                    rtsp.thread_error = None

                report_frame_count = 0
                inference_time_us = 0
                display_time_us = 0
                uart_time_us = 0
                last_rtsp_frame_count = rtsp.stream_frame_count
                last_rtsp_byte_count = rtsp.stream_byte_count
                last_report_ms = now_ms

    except KeyboardInterrupt:
        print("[%s] stopped by user" % CANDIDATE_ID)
    except BaseException as error:
        print("[%s] runtime failure: %r" % (CANDIDATE_ID, error))
        raise
    finally:
        if uart is not None:
            try:
                uart.write(b"$N#$N#$N#")
            except BaseException as error:
                print("UART final stop warning:", error)

        if rtsp is not None:
            rtsp.stop_worker()

        if sensor_started:
            try:
                sensor.stop()
            except BaseException as error:
                print("sensor stop warning:", error)

        if rtsp is not None:
            rtsp.stop_transport()

        if yolo is not None:
            try:
                yolo.deinit()
            except BaseException as error:
                print("YOLO cleanup warning:", error)

        if display_started:
            try:
                Display.deinit()
            except BaseException as error:
                print("display cleanup warning:", error)

        if uart is not None:
            try:
                uart.deinit()
            except BaseException as error:
                print("UART cleanup warning:", error)

        display_history = []

        try:
            MediaManager.deinit()
        except BaseException as error:
            print("media cleanup warning:", error)

        if nic is not None and NETWORK_MODE == "STA":
            try:
                nic.disconnect()
            except BaseException as error:
                print("STA disconnect warning:", error)

        gc.collect()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        print("[%s] cleanup complete" % CANDIDATE_ID)


if __name__ == "__main__":
    main()
