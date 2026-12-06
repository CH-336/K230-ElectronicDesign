"""
K230-H08G - packed-RGB fixed-ROI 320x96 YOLO11 FPS experiment

Status: HARDWARE-TESTED CANDIDATE / user reports good detection near 57 FPS

H08G preserves hardware-tested H08D's packed-RGB same-frame path, but AI2D
crops a fixed 640x192 pipe band and feeds a new 320x96 rectangular KModel.
The full 640x360 frame is still shown on the LCD, with the active ROI outlined.

RTSP, Wi-Fi, filtering, prediction, UART and motor control are absent.
"""

import os
import time
import gc

import nncase_runtime as nn
import ulab.numpy as np

from libs.YOLO import YOLO11
from libs.AI2D import Ai2d
from media.sensor import *
from media.display import *
from media.media import *


CANDIDATE_ID = "K230-H08G"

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

# Keep the 640x192 ROI and 320x96 model at the same 10:3 aspect ratio. Adjust
# ROI_Y only after looking at the green rectangle on the final fixed camera.
ROI_X = 0
# The latest H08F field log placed the ball centre at about y=214..309, so
# start with a lower band. Change only this value after the camera is fixed.
ROI_Y = 144
ROI_WIDTH = 640
ROI_HEIGHT = 192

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

    print("[%s] ROI model not found on SD card." % CANDIDATE_ID)
    print("Upload the new KModel to ONE of these paths:")
    for path in KMODEL_SEARCH_PATHS:
        print(" ", path)
    raise OSError("ROI KModel missing on K230 SD card")


def configure_packed_rgb_roi_preprocess(yolo):
    # Replace the default planar input with packed full-frame RGB. AI2D crops
    # the fixed pipe band before layout conversion and resize.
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
    best_index = 0
    best_score = scores[0]

    for index in range(1, len(boxes)):
        if scores[index] > best_score:
            best_index = index
            best_score = scores[index]

    box = boxes[best_index]
    return (
        int(round(box[0])) + ROI_X,
        int(round(box[1])) + ROI_Y,
        int(round(box[2])),
        int(round(box[3])),
        int(class_ids[best_index]),
        float(best_score),
    )


def draw_detection(frame_image, detection):
    frame_image.draw_rectangle(
        ROI_X,
        ROI_Y,
        ROI_WIDTH,
        ROI_HEIGHT,
        color=(0, 255, 0),
        thickness=2,
    )

    if detection is None:
        return

    x, y, width, height, class_id, score = detection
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
        last_report_ms = time.ticks_ms()
        shown_fps = 0.0
        shown_inference_ms = 0.0
        last_detection = None

        print("[%s] fixed-ROI rectangular-model benchmark started" % CANDIDATE_ID)
        print("Model:", kmodel_path)
        print(
            "RGB=%dx%d ROI=(%d,%d,%d,%d) model=%dx%d conf=%.2f"
            % (
                FRAME_WIDTH,
                FRAME_HEIGHT,
                ROI_X,
                ROI_Y,
                ROI_WIDTH,
                ROI_HEIGHT,
                MODEL_INPUT_SIZE[0],
                MODEL_INPUT_SIZE[1],
                CONFIDENCE_THRESHOLD,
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
            draw_detection(frame_image, last_detection)
            frame_image.draw_string_advanced(
                5,
                5,
                20,
                "ROI FPS %.1f  INF %.1fms"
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
                    detection_text = "conf=%.2f" % last_detection[5]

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
