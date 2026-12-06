"""
K230-H08 - pilot YOLO11 detection-only LCD benchmark

Status: CANDIDATE / host syntax checked / K230 hardware test pending

This is the smallest real-camera test for K230-H-YOLO11-03. It performs only
camera capture, YOLO11 detection and ST7701 LCD overlay. RTSP, Wi-Fi, Kalman
prediction, offset filtering, UART and motor control are deliberately absent.
"""

import os
import time
import gc
import image

from libs.YOLO import YOLO11
from media.sensor import *
from media.display import *
from media.media import *


CANDIDATE_ID = "K230-H08"

# Preferred short, independent SD-card path. Do not overwrite the known-good
# old model at /sdcard/stellball/yolo11n_det_320.kmodel.
KMODEL_SEARCH_PATHS = (
    "/sdcard/steel_ball_pilot_v1_320.kmodel",
    "/sdcard/stellball_pilot_v1/steel_ball_yolo11n_pilot_v1_uint8_320.kmodel",
)

LABELS = {0: "steel_ball"}
MODEL_INPUT_SIZE = [320, 320]
CONFIDENCE_THRESHOLD = 0.40
NMS_THRESHOLD = 0.45
MAX_BOXES_NUM = 5

# The model input is letterboxed from this practical camera resolution.
AI_WIDTH = 640
AI_HEIGHT = 360

# Existing 3.1-inch ST7701 configuration used by H04/H06.
LCD_WIDTH = 800
LCD_HEIGHT = 480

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


def detection_count(result):
    if result and result[0]:
        return len(result[0])
    return 0


def main():
    os.exitpoint(os.EXITPOINT_ENABLE)

    sensor = None
    yolo = None
    osd_img = None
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

        # Channel 0 is the LCD background video. It does not pass through YOLO.
        sensor.set_framesize(
            width=LCD_WIDTH,
            height=LCD_HEIGHT,
            chn=CAM_CHN_ID_0,
        )
        sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
        Display.bind_layer(
            **sensor.bind_info(chn=CAM_CHN_ID_0),
            layer=Display.LAYER_VIDEO1,
        )

        # Channel 2 is the only AI input.
        sensor.set_framesize(
            width=AI_WIDTH,
            height=AI_HEIGHT,
            chn=CAM_CHN_ID_2,
        )
        sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_2)

        osd_img = image.Image(LCD_WIDTH, LCD_HEIGHT, image.ARGB8888)

        yolo = YOLO11(
            task_type="detect",
            mode="video",
            kmodel_path=kmodel_path,
            labels=LABELS,
            rgb888p_size=[AI_WIDTH, AI_HEIGHT],
            model_input_size=MODEL_INPUT_SIZE,
            display_size=[LCD_WIDTH, LCD_HEIGHT],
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
        last_report_ms = time.ticks_ms()
        shown_fps = 0.0
        shown_inference_ms = 0.0
        last_detection_count = 0

        print("[%s] detection-only LCD benchmark started" % CANDIDATE_ID)
        print("Model:", kmodel_path)
        print(
            "AI=%dx%d model=%dx%d LCD=%dx%d conf=%.2f"
            % (
                AI_WIDTH,
                AI_HEIGHT,
                MODEL_INPUT_SIZE[0],
                MODEL_INPUT_SIZE[1],
                LCD_WIDTH,
                LCD_HEIGHT,
                CONFIDENCE_THRESHOLD,
            )
        )

        while True:
            os.exitpoint()

            frame_image = sensor.snapshot(chn=CAM_CHN_ID_2)
            frame_array = frame_image.to_numpy_ref()

            inference_start_us = time.ticks_us()
            result = yolo.run(frame_array)
            inference_time_us += time.ticks_diff(
                time.ticks_us(), inference_start_us)
            last_detection_count = detection_count(result)

            osd_img.clear()
            yolo.draw_result(result, osd_img)
            osd_img.draw_string_advanced(
                10,
                10,
                24,
                "FPS %.1f  INF %.1fms  DET %d"
                % (shown_fps, shown_inference_ms, last_detection_count),
                color=(255, 0, 255, 0),
            )
            Display.show_image(osd_img, 0, 0, Display.LAYER_OSD1)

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
                else:
                    shown_inference_ms = 0.0

                print(
                    "[%s] FPS=%.1f infer=%.2fms detections=%d"
                    % (
                        CANDIDATE_ID,
                        shown_fps,
                        shown_inference_ms,
                        last_detection_count,
                    )
                )

                report_frame_count = 0
                inference_time_us = 0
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

        osd_img = None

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
