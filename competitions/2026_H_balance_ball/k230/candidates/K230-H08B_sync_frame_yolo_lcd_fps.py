"""
K230-H08B - same-frame YOLO11 LCD composition experiment

Status: CANDIDATE / host syntax checked / K230 hardware test pending

Unlike H08, this experiment does not bind a newer channel-0 video frame behind
an older AI result. It displays the exact RGB frame used for inference, after
drawing the best detection on that frame. The complete picture is delayed by
processing, but the ball and box should remain visually synchronized.

RTSP, Wi-Fi, filtering, prediction, UART and motor control are absent.
"""

import os
import time
import gc

from libs.YOLO import YOLO11
from media.sensor import *
from media.display import *
from media.media import *


CANDIDATE_ID = "K230-H08B"

KMODEL_SEARCH_PATHS = (
    "/sdcard/steel_ball_pilot_v1_320.kmodel",
    "/sdcard/stellball_pilot_v1/steel_ball_yolo11n_pilot_v1_uint8_320.kmodel",
)

LABELS = {0: "steel_ball"}
MODEL_INPUT_SIZE = [320, 320]
CONFIDENCE_THRESHOLD = 0.40
NMS_THRESHOLD = 0.45
MAX_BOXES_NUM = 5

AI_WIDTH = 640
AI_HEIGHT = 360

LCD_WIDTH = 800
LCD_HEIGHT = 480
DISPLAY_X = (LCD_WIDTH - AI_WIDTH) // 2
DISPLAY_Y = (LCD_HEIGHT - AI_HEIGHT) // 2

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


def draw_detection(display_image, detection):
    if detection is None:
        return

    x, y, width, height, class_id, score = detection
    display_image.draw_rectangle(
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
    display_image.draw_string_advanced(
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

        # Only one camera output is used. This same frame feeds both YOLO and
        # the final LCD composition.
        sensor.set_framesize(
            width=AI_WIDTH,
            height=AI_HEIGHT,
            chn=CAM_CHN_ID_2,
        )
        sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_2)

        yolo = YOLO11(
            task_type="detect",
            mode="video",
            kmodel_path=kmodel_path,
            labels=LABELS,
            rgb888p_size=[AI_WIDTH, AI_HEIGHT],
            model_input_size=MODEL_INPUT_SIZE,
            display_size=[AI_WIDTH, AI_HEIGHT],
            conf_thresh=CONFIDENCE_THRESHOLD,
            nms_thresh=NMS_THRESHOLD,
            max_boxes_num=MAX_BOXES_NUM,
            debug_mode=0,
        )
        yolo.config_preprocess()

        sensor.run()
        sensor_started = True

        total_frame_count = 0
        report_frame_count = 0
        inference_time_us = 0
        compose_time_us = 0
        last_report_ms = time.ticks_ms()
        shown_fps = 0.0
        shown_inference_ms = 0.0
        shown_compose_ms = 0.0
        last_detection = None

        print("[%s] same-frame LCD experiment started" % CANDIDATE_ID)
        print("Model:", kmodel_path)
        print(
            "AI/display frame=%dx%d LCD=%dx%d conf=%.2f"
            % (
                AI_WIDTH,
                AI_HEIGHT,
                LCD_WIDTH,
                LCD_HEIGHT,
                CONFIDENCE_THRESHOLD,
            )
        )
        print("The whole image is processed; ball and box use the same frame.")

        while True:
            os.exitpoint()

            frame_image = sensor.snapshot(chn=CAM_CHN_ID_2)
            frame_array = frame_image.to_numpy_ref()

            inference_start_us = time.ticks_us()
            result = yolo.run(frame_array)
            inference_time_us += time.ticks_diff(
                time.ticks_us(),
                inference_start_us,
            )
            last_detection = select_best_detection(result)

            compose_start_us = time.ticks_us()
            display_image = frame_image.to_rgb888()
            draw_detection(display_image, last_detection)
            display_image.draw_string_advanced(
                5,
                5,
                20,
                "SYNC FPS %.1f  INF %.1fms"
                % (shown_fps, shown_inference_ms),
                color=(0, 255, 0),
            )
            Display.show_image(
                display_image,
                DISPLAY_X,
                DISPLAY_Y,
                Display.LAYER_OSD1,
            )
            compose_time_us += time.ticks_diff(
                time.ticks_us(),
                compose_start_us,
            )

            del display_image
            del result
            del frame_array
            del frame_image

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
                    shown_compose_ms = (
                        compose_time_us / report_frame_count / 1000.0
                    )
                else:
                    shown_inference_ms = 0.0
                    shown_compose_ms = 0.0

                if last_detection is None:
                    detection_text = "ball=NOT_FOUND"
                else:
                    detection_text = "conf=%.2f" % last_detection[5]

                print(
                    "[%s] FPS=%.1f infer=%.2fms compose=%.2fms %s"
                    % (
                        CANDIDATE_ID,
                        shown_fps,
                        shown_inference_ms,
                        shown_compose_ms,
                        detection_text,
                    )
                )

                report_frame_count = 0
                inference_time_us = 0
                compose_time_us = 0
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
