"""
K230-H08K - H08I UART2 ruler with refined left-side-only calibration

Status: STOPPED / left calibration invalidated by a changed pipe pose

The full 640x360 display, 320x96 fixed-ROI model, UART pins and protocol are
preserved. The right half keeps H08I's original identity mapping because its
reported error is at most about 0.1 cm. Eight user-measured left-side points
correct the camera offset/perspective with monotonic piecewise interpolation.
The detected ball-centre offset is transmitted over UART2 as ASCII:

    valid:       $B,+03.42# or $B,-03.42#
    target lost: $N#

Left is negative and right is positive. There is no prediction or filtering.
"""

import os
import time
import gc

import nncase_runtime as nn
import ulab.numpy as np

from machine import FPIOA, UART
from libs.YOLO import YOLO11
from libs.AI2D import Ai2d
from media.sensor import *
from media.display import *
from media.media import *


CANDIDATE_ID = "K230-H08K"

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

# H08I nominal reading -> measured physical ball-centre position.
#
# These refined left-side readings supersede H08J's earlier approximate
# five-point table. The right side remains exactly identity-mapped.
# The nominal -11.80 reading was observed with the ball touching the left end;
# for a 25 cm pipe and an approximately 1 cm ball, that physical ball-centre
# position is -12.00 cm. Pipe geometry itself remains anchored at -12.50 cm.
# Keep both tuples strictly increasing and with identical lengths.
CALIBRATION_NOMINAL_CM = (
    -12.50,
    -11.80,
    -10.43,
    -8.66,
    -5.70,
    -3.20,
    -2.73,
    -2.11,
    -1.09,
    0.00,
    12.50,
)
CALIBRATION_PHYSICAL_CM = (
    -12.50,
    -12.00,
    -10.55,
    -8.95,
    -6.40,
    -3.65,
    -3.10,
    -2.30,
    -1.20,
    0.00,
    12.50,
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

# Board-side UART2 mapping used by this workspace and the local CanMV example.
UART_TX_PIN = 11
UART_RX_PIN = 12
UART_BAUDRATE = 115200

REPORT_INTERVAL_MS = 1000
GC_INTERVAL_FRAMES = 30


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
    if len(CALIBRATION_NOMINAL_CM) != len(CALIBRATION_PHYSICAL_CM):
        raise ValueError("calibration tuple lengths must match")
    if len(CALIBRATION_NOMINAL_CM) < 2:
        raise ValueError("calibration needs at least two points")
    for index in range(1, len(CALIBRATION_NOMINAL_CM)):
        if (
            CALIBRATION_NOMINAL_CM[index]
            <= CALIBRATION_NOMINAL_CM[index - 1]
        ):
            raise ValueError("nominal calibration points must increase")
        if (
            CALIBRATION_PHYSICAL_CM[index]
            <= CALIBRATION_PHYSICAL_CM[index - 1]
        ):
            raise ValueError("physical calibration points must increase")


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


def interpolate_piecewise(value, input_points, output_points):
    if value <= input_points[0]:
        return output_points[0]
    if value >= input_points[-1]:
        return output_points[-1]

    for index in range(1, len(input_points)):
        right_input = input_points[index]
        if value <= right_input:
            left_input = input_points[index - 1]
            fraction = (
                (value - left_input)
                / (right_input - left_input)
            )
            return (
                output_points[index - 1]
                + fraction
                * (
                    output_points[index]
                    - output_points[index - 1]
                )
            )

    return output_points[-1]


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


def x_to_offset_cm(center_x):
    nominal_cm = x_to_nominal_cm(center_x)
    return interpolate_piecewise(
        nominal_cm,
        CALIBRATION_NOMINAL_CM,
        CALIBRATION_PHYSICAL_CM,
    )


def offset_cm_to_x(offset_cm):
    nominal_cm = interpolate_piecewise(
        offset_cm,
        CALIBRATION_PHYSICAL_CM,
        CALIBRATION_NOMINAL_CM,
    )
    return nominal_cm_to_x(nominal_cm)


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

    frame_image.draw_line(
        PIPE_LEFT_X,
        RULER_Y,
        PIPE_RIGHT_X,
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
        PIPE_LEFT_X,
        RULER_Y - 12,
        PIPE_LEFT_X,
        RULER_Y + 12,
        color=ruler_color,
        thickness=2,
    )
    frame_image.draw_line(
        PIPE_RIGHT_X,
        RULER_Y - 12,
        PIPE_RIGHT_X,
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
        PIPE_LEFT_X,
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
        PIPE_RIGHT_X - 43,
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

    sensor = None
    yolo = None
    uart = None
    fpioa = None
    sensor_started = False
    display_started = False
    display_history = []

    try:
        validate_geometry()
        kmodel_path = resolve_kmodel_path()
        fpioa, uart = configure_uart()
        # On startup, tell the controller that no valid position exists yet.
        uart.write(b"$N#$N#$N#")

        sensor = Sensor()
        sensor.reset()

        Display.init(
            Display.ST7701,
            width=LCD_WIDTH,
            height=LCD_HEIGHT,
            osd_num=1,
            to_ide=False,
        )
        display_started = True

        sensor.set_framesize(
            width=FRAME_WIDTH,
            height=FRAME_HEIGHT,
            chn=CAM_CHN_ID_2,
        )
        sensor.set_pixformat(Sensor.RGB888, chn=CAM_CHN_ID_2)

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

        total_frame_count = 0
        report_frame_count = 0
        inference_time_us = 0
        display_time_us = 0
        uart_time_us = 0
        last_report_ms = time.ticks_ms()
        shown_fps = 0.0
        shown_inference_ms = 0.0
        last_measurement = None
        last_uart_frame = b"$N#"

        print("[%s] ruler and UART position candidate started" % CANDIDATE_ID)
        print("Model:", kmodel_path)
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
            "calibrated ruler: left=(%d,-12.5cm) center=(%d,0cm) "
            "right=(%d,+12.5cm), %d anchors"
            % (
                PIPE_LEFT_X,
                PIPE_CENTER_X,
                PIPE_RIGHT_X,
                len(CALIBRATION_NOMINAL_CM),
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
                "H08K FPS %.1f  INF %.1fms"
                % (shown_fps, shown_inference_ms),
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

                if last_measurement is None:
                    measurement_text = "lost TX=$N#"
                else:
                    measurement_text = "offset=%+.2fcm TX=%s" % (
                        last_measurement[2],
                        last_uart_frame.decode("utf-8"),
                    )

                print(
                    "[%s] FPS=%.1f infer=%.2fms display=%.2fms "
                    "uart=%.3fms %s"
                    % (
                        CANDIDATE_ID,
                        shown_fps,
                        shown_inference_ms,
                        shown_display_ms,
                        shown_uart_ms,
                        measurement_text,
                    )
                )

                report_frame_count = 0
                inference_time_us = 0
                display_time_us = 0
                uart_time_us = 0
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

        if sensor_started:
            try:
                sensor.stop()
            except BaseException as error:
                print("sensor stop warning:", error)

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

        gc.collect()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        print("[%s] cleanup complete" % CANDIDATE_ID)


if __name__ == "__main__":
    main()
