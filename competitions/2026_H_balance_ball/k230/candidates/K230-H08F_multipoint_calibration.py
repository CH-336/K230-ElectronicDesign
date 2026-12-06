"""
K230-H08F - fixed-camera multi-point position calibration

Status: CANDIDATE / derived from hardware-stable H08D / hardware test pending

H08F preserves H08D's same-frame packed-RGB YOLO path. It records the median
ball centre at a sequence of known physical positions. The resulting 1-D
lookup table absorbs fixed perspective, crop and lens-distortion effects
without running real-time image undistortion.

Press the board key once to collect the current prompted position. A capture
is accepted only when the detected centre remains stable. RTSP, Wi-Fi,
filtering, prediction, UART and motor control are absent.
"""

import os
import time
import gc

import nncase_runtime as nn
import ulab.numpy as np

from machine import Pin
from machine import FPIOA
from libs.YOLO import YOLO11
from libs.AI2D import Ai2d
from libs.Utils import letterbox_pad_param
from media.sensor import *
from media.display import *
from media.media import *


CANDIDATE_ID = "K230-H08F"

KMODEL_SEARCH_PATHS = (
    "/sdcard/steel_ball_pilot_v1_320.kmodel",
    "/sdcard/stellball_pilot_v1/steel_ball_yolo11n_pilot_v1_uint8_320.kmodel",
)

LABELS = {0: "steel_ball"}
MODEL_INPUT_SIZE = [320, 320]
CONFIDENCE_THRESHOLD = 0.40
NMS_THRESHOLD = 0.45
MAX_BOXES_NUM = 5

FRAME_WIDTH = 640
FRAME_HEIGHT = 360

# Three physical references that do not require a graduated pipe. With a
# 25 cm pipe and a 1.0 cm ball, the ball centre is 12.0 cm from
# the pipe centre when the ball touches either end:
#   25 / 2 - 1.0 / 2 = 12.0 cm
PIPE_LENGTH_CM = 25.0
BALL_DIAMETER_CM = 1.0
END_TOUCH_CENTER_CM = (
    PIPE_LENGTH_CM - BALL_DIAMETER_CM
) * 0.5
CALIBRATION_TARGETS_CM = (
    -END_TOUCH_CENTER_CM,
    0.0,
    END_TOUCH_CENTER_CM,
)
CALIBRATION_TARGET_NAMES = (
    "TOUCH LEFT END",
    "PIPE PHYSICAL CENTER",
    "TOUCH RIGHT END",
)
CALIBRATION_SAMPLES = 45
MAX_CAPTURE_SPREAD_X_PX = 6.0
MAX_CAPTURE_SPREAD_Y_PX = 6.0
KEY_DEBOUNCE_MS = 250

LCD_WIDTH = 800
LCD_HEIGHT = 480
DISPLAY_X = (LCD_WIDTH - FRAME_WIDTH) // 2
DISPLAY_Y = (LCD_HEIGHT - FRAME_HEIGHT) // 2

REPORT_INTERVAL_MS = 1000
GC_INTERVAL_FRAMES = 30


def init_board_key():
    board_name = os.uname()[-1]
    if board_name == "k230_canmv_lckfb":
        key_pin_number = 53
        key_active_value = 1
    elif board_name == "k230_canmv_01studio":
        key_pin_number = 21
        key_active_value = 0
    else:
        raise OSError(
            "unsupported board key mapping: %s" % board_name
        )

    fpioa = FPIOA()
    fpioa.set_function(
        key_pin_number,
        FPIOA.GPIO0 + key_pin_number,
    )
    if key_active_value == 0:
        key = Pin(
            key_pin_number,
            Pin.IN,
            Pin.PULL_UP,
        )
    else:
        key = Pin(
            key_pin_number,
            Pin.IN,
            Pin.PULL_DOWN,
        )
    del fpioa
    return key, key_active_value, board_name, key_pin_number


def resolve_kmodel_path():
    for path in KMODEL_SEARCH_PATHS:
        try:
            os.stat(path)
            print("[%s] model found: %s" % (CANDIDATE_ID, path))
            return path
        except OSError:
            pass

    print("[%s] pilot model not found on SD card." % CANDIDATE_ID)
    print("Upload the new KModel to ONE of these paths:")
    for path in KMODEL_SEARCH_PATHS:
        print(" ", path)
    raise OSError("pilot KModel missing on K230 SD card")


def configure_packed_rgb_preprocess(yolo):
    # Replace YOLO11's default planar NCHW input with packed RGB HWC input.
    del yolo.ai2d
    yolo.ai2d = Ai2d(yolo.debug_mode)
    yolo.ai2d.set_ai2d_dtype(
        nn.ai2d_format.RGB_packed,
        nn.ai2d_format.NCHW_FMT,
        np.uint8,
        np.uint8,
    )

    top, bottom, left, right, yolo.scale = letterbox_pad_param(
        [FRAME_WIDTH, FRAME_HEIGHT],
        MODEL_INPUT_SIZE,
    )
    yolo.ai2d.pad(
        [0, 0, 0, 0, top, bottom, left, right],
        0,
        [128, 128, 128],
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
    best_index = 0
    best_score = scores[0]

    for index in range(1, len(boxes)):
        if scores[index] > best_score:
            best_index = index
            best_score = scores[index]

    box = boxes[best_index]
    return (
        int(round(box[0])),
        int(round(box[1])),
        int(round(box[2])),
        int(round(box[3])),
        int(class_ids[best_index]),
        float(best_score),
    )


def detection_center(detection):
    if detection is None:
        return None
    return (
        float(detection[0]) + float(detection[2]) * 0.5,
        float(detection[1]) + float(detection[3]) * 0.5,
    )


def median(values):
    ordered = list(values)
    ordered.sort()
    count = len(ordered)
    middle = count // 2
    if count & 1:
        return float(ordered[middle])
    return (
        float(ordered[middle - 1])
        + float(ordered[middle])
    ) * 0.5


def print_calibration_table(calibration_points):
    print("")
    print("[%s] CALIBRATION COMPLETE" % CANDIDATE_ID)
    print("# (physical_cm, median_x_px, median_y_px)")
    print("CALIBRATION_POINTS = (")
    for point in calibration_points:
        print(
            "    (%+.3f, %.3f, %.3f),"
            % (point[0], point[1], point[2])
        )
    print(")")
    print("# Capture spreads for verification:")
    for point in calibration_points:
        print(
            "# cm=%+.3f spread_x=%.3f spread_y=%.3f"
            % (point[0], point[3], point[4])
        )
    print("")


def draw_calibration(
    frame_image,
    detection,
    target_index,
    capture_active,
    sample_count,
    message,
    shown_fps,
    shown_inference_ms,
):
    if detection is not None:
        x, y, width, height, class_id, score = detection
        center_x, center_y = detection_center(detection)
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
        detection_text = "x=%.1f y=%.1f conf=%.2f" % (
            center_x,
            center_y,
            score,
        )
    else:
        detection_text = "BALL NOT FOUND"

    if target_index < len(CALIBRATION_TARGETS_CM):
        target_text = "POINT %d/%d  %s" % (
            target_index + 1,
            len(CALIBRATION_TARGETS_CM),
            CALIBRATION_TARGET_NAMES[target_index],
        )
        if capture_active:
            action_text = "CAPTURE %d/%d" % (
                sample_count,
                CALIBRATION_SAMPLES,
            )
        else:
            action_text = "PLACE BALL, THEN PRESS KEY"
    else:
        target_text = "CALIBRATION COMPLETE"
        action_text = "COPY TABLE FROM SERIAL"

    frame_image.draw_string_advanced(
        5,
        5,
        20,
        "SYNC FPS %.1f INF %.1fms" % (
            shown_fps,
            shown_inference_ms,
        ),
        color=(0, 255, 0),
    )
    frame_image.draw_string_advanced(
        5,
        32,
        20,
        target_text,
        color=(255, 255, 0),
    )
    frame_image.draw_string_advanced(
        5,
        59,
        20,
        action_text,
        color=(255, 255, 0),
    )
    frame_image.draw_string_advanced(
        5,
        86,
        20,
        detection_text,
        color=(255, 255, 0),
    )
    if message:
        frame_image.draw_string_advanced(
            5,
            113,
            18,
            message,
            color=(0, 255, 255),
        )

def main():
    os.exitpoint(os.EXITPOINT_ENABLE)

    sensor = None
    yolo = None
    sensor_started = False
    display_started = False
    display_history = []
    key = None

    try:
        kmodel_path = resolve_kmodel_path()
        key, key_active_value, board_name, key_pin_number = init_board_key()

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
            rgb888p_size=[FRAME_WIDTH, FRAME_HEIGHT],
            model_input_size=MODEL_INPUT_SIZE,
            display_size=[FRAME_WIDTH, FRAME_HEIGHT],
            conf_thresh=CONFIDENCE_THRESHOLD,
            nms_thresh=NMS_THRESHOLD,
            max_boxes_num=MAX_BOXES_NUM,
            debug_mode=0,
        )
        configure_packed_rgb_preprocess(yolo)

        sensor.run()
        sensor_started = True

        total_frame_count = 0
        report_frame_count = 0
        inference_time_us = 0
        display_time_us = 0
        last_report_ms = time.ticks_ms()
        shown_fps = 0.0
        shown_inference_ms = 0.0
        last_detection = None
        target_index = 0
        calibration_points = []
        capture_active = False
        capture_x_values = []
        capture_y_values = []
        message = ""
        key_was_down = key.value() == key_active_value
        last_key_event_ms = time.ticks_add(
            time.ticks_ms(),
            -KEY_DEBOUNCE_MS,
        )

        print("[%s] multi-point calibration started" % CANDIDATE_ID)
        print("Model:", kmodel_path)
        print(
            "Board: %s key=GPIO%d active=%d"
            % (board_name, key_pin_number, key_active_value)
        )
        print(
            "RGB=%dx%d AI2D=RGB_packed->NCHW model=%dx%d conf=%.2f"
            % (
                FRAME_WIDTH,
                FRAME_HEIGHT,
                MODEL_INPUT_SIZE[0],
                MODEL_INPUT_SIZE[1],
                CONFIDENCE_THRESHOLD,
            )
        )
        print("Targets (cm):", CALIBRATION_TARGETS_CM)
        print(
            "Pipe=%.1fcm ball_diameter=%.1fcm end_center=%.1fcm"
            % (
                PIPE_LENGTH_CM,
                BALL_DIAMETER_CM,
                END_TOUCH_CENTER_CM,
            )
        )
        print(
            "Place the ball at the prompted physical reference, "
            "then press the board key once."
        )

        while True:
            os.exitpoint()

            frame_image = sensor.snapshot(chn=CAM_CHN_ID_2)
            frame_array = frame_image.to_numpy_ref()

            # reshape() only adds the batch dimension; it does not copy pixels.
            inference_array = frame_array.reshape(
                (1, FRAME_HEIGHT, FRAME_WIDTH, 3)
            )

            inference_start_us = time.ticks_us()
            result = yolo.run(inference_array)
            inference_time_us += time.ticks_diff(
                time.ticks_us(),
                inference_start_us,
            )
            last_detection = select_best_detection(result)

            now_ms = time.ticks_ms()
            key_is_down = key.value() == key_active_value
            key_pressed = (
                key_is_down
                and not key_was_down
                and time.ticks_diff(now_ms, last_key_event_ms)
                >= KEY_DEBOUNCE_MS
            )
            key_was_down = key_is_down

            if key_pressed:
                last_key_event_ms = now_ms
                if target_index >= len(CALIBRATION_TARGETS_CM):
                    message = "DONE - RESTART TO REPEAT"
                elif capture_active:
                    capture_active = False
                    capture_x_values = []
                    capture_y_values = []
                    message = "CAPTURE CANCELLED"
                    print("[%s] capture cancelled" % CANDIDATE_ID)
                elif last_detection is None:
                    message = "BALL NOT FOUND - TRY AGAIN"
                    print(
                        "[%s] cannot capture: ball not found"
                        % CANDIDATE_ID
                    )
                else:
                    capture_active = True
                    capture_x_values = []
                    capture_y_values = []
                    message = "HOLD BALL STILL"
                    print(
                        "[%s] collecting %s target=%+.1fcm"
                        % (
                            CANDIDATE_ID,
                            CALIBRATION_TARGET_NAMES[target_index],
                            CALIBRATION_TARGETS_CM[target_index],
                        )
                    )

            if capture_active and last_detection is not None:
                center_x, center_y = detection_center(last_detection)
                capture_x_values.append(center_x)
                capture_y_values.append(center_y)

                if len(capture_x_values) >= CALIBRATION_SAMPLES:
                    median_x = median(capture_x_values)
                    median_y = median(capture_y_values)
                    spread_x = (
                        max(capture_x_values)
                        - min(capture_x_values)
                    )
                    spread_y = (
                        max(capture_y_values)
                        - min(capture_y_values)
                    )
                    capture_active = False

                    if (
                        spread_x <= MAX_CAPTURE_SPREAD_X_PX
                        and spread_y <= MAX_CAPTURE_SPREAD_Y_PX
                    ):
                        physical_cm = CALIBRATION_TARGETS_CM[
                            target_index
                        ]
                        calibration_points.append(
                            (
                                physical_cm,
                                median_x,
                                median_y,
                                spread_x,
                                spread_y,
                            )
                        )
                        print(
                            "[%s] ACCEPT cm=%+.1f x=%.3f y=%.3f "
                            "spread=(%.2f,%.2f)"
                            % (
                                CANDIDATE_ID,
                                physical_cm,
                                median_x,
                                median_y,
                                spread_x,
                                spread_y,
                            )
                        )
                        target_index += 1
                        capture_x_values = []
                        capture_y_values = []

                        if target_index >= len(
                            CALIBRATION_TARGETS_CM
                        ):
                            message = "COMPLETE - CHECK SERIAL"
                            print_calibration_table(
                                calibration_points
                            )
                        else:
                            message = "ACCEPTED - MOVE TO NEXT MARK"
                    else:
                        message = (
                            "UNSTABLE %.1f/%.1fpx - RETRY"
                            % (spread_x, spread_y)
                        )
                        print(
                            "[%s] REJECT unstable target=%+.1fcm "
                            "spread=(%.2f,%.2f)"
                            % (
                                CANDIDATE_ID,
                                CALIBRATION_TARGETS_CM[
                                    target_index
                                ],
                                spread_x,
                                spread_y,
                            )
                        )
                        capture_x_values = []
                        capture_y_values = []

            display_start_us = time.ticks_us()
            draw_calibration(
                frame_image,
                last_detection,
                target_index,
                capture_active,
                len(capture_x_values),
                message,
                shown_fps,
                shown_inference_ms,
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

            # Preserve two submitted sensor buffers for zero-copy LCD scanout.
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
                else:
                    shown_inference_ms = 0.0
                    shown_display_ms = 0.0

                if last_detection is None:
                    detection_text = "ball=NOT_FOUND"
                else:
                    center_x, center_y = detection_center(
                        last_detection
                    )
                    detection_text = (
                        "center=(%.1f,%.1f) conf=%.2f point=%d/%d"
                        % (
                            center_x,
                            center_y,
                            last_detection[5],
                            min(
                                target_index + 1,
                                len(CALIBRATION_TARGETS_CM),
                            ),
                            len(CALIBRATION_TARGETS_CM),
                        )
                    )

                print(
                    "[%s] FPS=%.1f infer=%.2fms display=%.2fms %s"
                    % (
                        CANDIDATE_ID,
                        shown_fps,
                        shown_inference_ms,
                        shown_display_ms,
                        detection_text,
                    )
                )

                report_frame_count = 0
                inference_time_us = 0
                display_time_us = 0
                last_report_ms = now_ms

    except KeyboardInterrupt:
        print("[%s] stopped by user" % CANDIDATE_ID)
    except BaseException as error:
        print("[%s] runtime failure: %r" % (CANDIDATE_ID, error))
        raise
    finally:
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

        display_history = []
        key = None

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
