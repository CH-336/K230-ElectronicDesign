"""
K230-H-YOLO11-02 live camera benchmark.

Runs only camera capture, YOLO11 inference and local LCD overlay. RTSP, Wi-Fi,
tracking filters and motor control are deliberately disabled.
"""

import os
import time
import gc
import image

from libs.YOLO import YOLO11
from media.sensor import *
from media.display import *
from media.media import *


TEST_ID = "K230-H-YOLO11-02-CAM"

KMODEL_PATH = "/sdcard/stellball_v2/rectangle_center_yolo11_uint8_320.kmodel"
LABELS = {0: "steel_ball"}
MODEL_INPUT_SIZE = [320, 320]
CONFIDENCE_THRESHOLD = 0.25
NMS_THRESHOLD = 0.45
MAX_BOXES_NUM = 10

# Keep the AI image at the same practical resolution used by the H-series
# candidates. The model itself still receives a 320x320 letterboxed tensor.
AI_WIDTH = 640
AI_HEIGHT = 360

# This is the ST7701 configuration already used by the current 3.1-inch screen.
LCD_WIDTH = 800
LCD_HEIGHT = 480

REPORT_INTERVAL_MS = 1000
GC_INTERVAL_FRAMES = 30


def main():
    os.exitpoint(os.EXITPOINT_ENABLE)

    sensor = None
    yolo = None
    osd_img = None
    sensor_started = False
    display_started = False

    try:
        os.stat(KMODEL_PATH)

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

        # Channel 0 goes directly to the LCD as the background video layer.
        sensor.set_framesize(
            width=LCD_WIDTH,
            height=LCD_HEIGHT,
            chn=CAM_CHN_ID_0,
        )
        sensor.set_pixformat(
            Sensor.YUV420SP,
            chn=CAM_CHN_ID_0,
        )
        Display.bind_layer(
            **sensor.bind_info(chn=CAM_CHN_ID_0),
            layer=Display.LAYER_VIDEO1
        )

        # Channel 2 supplies RGB planar data to YOLO.
        sensor.set_framesize(
            width=AI_WIDTH,
            height=AI_HEIGHT,
            chn=CAM_CHN_ID_2,
        )
        sensor.set_pixformat(
            Sensor.RGBP888,
            chn=CAM_CHN_ID_2,
        )

        osd_img = image.Image(
            LCD_WIDTH,
            LCD_HEIGHT,
            image.ARGB8888,
        )

        yolo = YOLO11(
            task_type="detect",
            mode="video",
            kmodel_path=KMODEL_PATH,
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
        display_fps = 0.0
        display_inference_ms = 0.0

        print("[%s] live YOLO benchmark started" % TEST_ID)
        print("Model:", KMODEL_PATH)
        print(
            "AI=%dx%d model=%dx%d LCD=%dx%d"
            % (
                AI_WIDTH,
                AI_HEIGHT,
                MODEL_INPUT_SIZE[0],
                MODEL_INPUT_SIZE[1],
                LCD_WIDTH,
                LCD_HEIGHT,
            )
        )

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

            osd_img.clear()
            yolo.draw_result(result, osd_img)
            osd_img.draw_string_advanced(
                10,
                10,
                24,
                "FPS %.1f  INFER %.1fms"
                % (display_fps, display_inference_ms),
                color=(255, 0, 255, 0),
            )
            Display.show_image(
                osd_img,
                0,
                0,
                Display.LAYER_OSD1,
            )

            total_frame_count += 1
            report_frame_count += 1

            if total_frame_count % GC_INTERVAL_FRAMES == 0:
                gc.collect()

            now_ms = time.ticks_ms()
            elapsed_ms = time.ticks_diff(now_ms, last_report_ms)
            if elapsed_ms >= REPORT_INTERVAL_MS:
                display_fps = report_frame_count * 1000.0 / elapsed_ms
                display_inference_ms = (
                    inference_time_us / report_frame_count / 1000.0
                )

                detection_count = 0
                if result and result[0]:
                    detection_count = len(result[0])

                print(
                    "[%s] FPS=%.1f infer=%.2fms detections=%d"
                    % (
                        TEST_ID,
                        display_fps,
                        display_inference_ms,
                        detection_count,
                    )
                )

                report_frame_count = 0
                inference_time_us = 0
                last_report_ms = now_ms

    except KeyboardInterrupt:
        print("[%s] stopped by user" % TEST_ID)
    except BaseException as error:
        print("[%s] runtime failure: %r" % (TEST_ID, error))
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
        print("[%s] cleanup complete" % TEST_ID)


if __name__ == "__main__":
    main()
