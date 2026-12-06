"""
K230-H08E - same-frame YOLO11 position measurement

Status: CANDIDATE / derived from hardware-stable H08D / hardware test pending

H08E preserves H08D's packed-RGB, same-frame AI2D path. The frame used for
YOLO is also the frame shown on the LCD, so the box, cross and ball remain
time-aligned. It adds only a fixed centre line and a provisional one-point
pixel-to-centimetre conversion.

RTSP, Wi-Fi, filtering, prediction, UART and motor control are absent.
"""

import os
import time
import gc

import nncase_runtime as nn
import ulab.numpy as np

from libs.YOLO import YOLO11
from libs.AI2D import Ai2d
from libs.Utils import letterbox_pad_param
from media.sensor import *
from media.display import *
from media.media import *


CANDIDATE_ID = "K230-H08E"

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

# Fixed-camera longitudinal reference. Positive is to the right.
POSITION_CENTER_X = FRAME_WIDTH / 2
POSITION_SIGN = 1.0

# Provisional one-point calibration from the installed-camera test:
# H09 displayed 3.65 cm for a physically measured 2.30 cm shift.
# Its old 18.0505 px/cm scale therefore observed about 65.88 pixels:
#   18.0505 * 3.65 / 2.30 = 28.6454 px/cm
# This is better than the focal-length estimate, but it is not a final
# endpoint calibration. Replace it after measuring multiple known positions.
POSITION_PIXELS_PER_CM = 28.645425
CALIBRATION_LABEL = "CAL1"

LCD_WIDTH = 800
LCD_HEIGHT = 480
DISPLAY_X = (LCD_WIDTH - FRAME_WIDTH) // 2
DISPLAY_Y = (LCD_HEIGHT - FRAME_HEIGHT) // 2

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


def detection_position(detection):
    if detection is None:
        return None

    x, y, width, height, unused_class_id, score = detection
    center_x = float(x) + float(width) * 0.5
    center_y = float(y) + float(height) * 0.5
    offset_px = POSITION_SIGN * (center_x - POSITION_CENTER_X)
    offset_cm = offset_px / POSITION_PIXELS_PER_CM
    return center_x, center_y, offset_px, offset_cm, score


def draw_measurement(frame_image, detection):
    center_line_x = int(round(POSITION_CENTER_X))
    frame_image.draw_line(
        center_line_x,
        0,
        center_line_x,
        FRAME_HEIGHT - 1,
        color=(0, 255, 0),
        thickness=2,
    )

    if detection is None:
        frame_image.draw_string_advanced(
            5,
            32,
            20,
            "BALL NOT FOUND",
            color=(255, 255, 0),
        )
        return

    x, y, width, height, class_id, score = detection
    center_x, center_y, offset_px, offset_cm, unused_score = (
        detection_position(detection)
    )
    frame_image.draw_rectangle(
        x,
        y,
        width,
        height,
        color=(255, 0, 0),
        thickness=3,
    )
    text_y = y - 24
    if text_y < 28:
        text_y = y + height + 2
    frame_image.draw_string_advanced(
        x,
        text_y,
        20,
        "%s %.2f" % (LABELS[class_id], score),
        color=(255, 0, 0),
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
        "%+.1fpx  %+.2fcm %s"
        % (offset_px, offset_cm, CALIBRATION_LABEL),
        color=(255, 255, 0),
    )


def main():
    os.exitpoint(os.EXITPOINT_ENABLE)

    sensor = None
    yolo = None
    sensor_started = False
    display_started = False
    display_history = []

    try:
        kmodel_path = resolve_kmodel_path()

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

        print("[%s] same-frame position measurement started" % CANDIDATE_ID)
        print("Model:", kmodel_path)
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
        print(
            "position: center_x=%.1f scale=%.6fpx/cm source=%s"
            % (
                POSITION_CENTER_X,
                POSITION_PIXELS_PER_CM,
                CALIBRATION_LABEL,
            )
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

            display_start_us = time.ticks_us()
            draw_measurement(frame_image, last_detection)
            frame_image.draw_string_advanced(
                5,
                5,
                20,
                "SYNC FPS %.1f  INF %.1fms"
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
                    position = detection_position(last_detection)
                    detection_text = (
                        "center_x=%.1f offset=%+.1fpx/%+.2fcm "
                        "conf=%.2f"
                        % (
                            position[0],
                            position[2],
                            position[3],
                            position[4],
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
