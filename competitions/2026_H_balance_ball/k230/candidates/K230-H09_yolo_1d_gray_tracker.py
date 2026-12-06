"""
K230-H09 - YOLO reacquisition + high-rate 1-D grayscale tracker

Status: TESTED BUT UNSTABLE / STOPPED for control use

The steel ball is constrained to a fixed pipe. YOLO11 is therefore used only
for reliable low-rate reacquisition. Between YOLO updates, a small grayscale
template is matched near the temporally predicted position. Local edge/Hough
circle detection is used only when template matching fails.

This candidate measures position only. It has no RTSP, UART or motor output.
Predicted-only frames are never counted as fresh measurements and are no
longer drawn or reported as valid ball positions.
"""

import os
import time
import gc
import math
import image

from libs.YOLO import YOLO11
from media.sensor import *
from media.display import *
from media.media import *


CANDIDATE_ID = "K230-H09"

KMODEL_SEARCH_PATHS = (
    "/sdcard/steel_ball_pilot_v1_320.kmodel",
    "/sdcard/stellball_pilot_v1/steel_ball_yolo11n_pilot_v1_uint8_320.kmodel",
    "/sdcard/stellball_v2/rectangle_center_yolo11_uint8_320.kmodel",
)

LABELS = {0: "steel_ball"}
MODEL_INPUT_SIZE = [320, 320]
CONFIDENCE_THRESHOLD = 0.40
NMS_THRESHOLD = 0.45
MAX_BOXES_NUM = 5

FRAME_WIDTH = 640
FRAME_HEIGHT = 360

LCD_WIDTH = 800
LCD_HEIGHT = 480

# The old cup-ranging project measured FX_PIXEL=1000 at 1280x720 and reported
# about 1 cm mounted B-point ranging error. If this is the same GC2093/lens and
# the current 640x360 path is an exact half-scale image, fx becomes 500 pixels.
CAMERA_TO_PIPE_CM = 27.7
REFERENCE_FX_PIXEL = 1000.0
REFERENCE_IMAGE_WIDTH = 1280.0
CURRENT_FX_PIXEL = (
    REFERENCE_FX_PIXEL * FRAME_WIDTH / REFERENCE_IMAGE_WIDTH
)

# ---------- Pipe geometry calibration ----------
# This first scale is estimated from the old focal-length result:
#   pixels_per_cm = current_fx / camera_to_pipe_distance
#   pipe_span_px  = pixels_per_cm * 25 cm
# It provides usable initial centimetres, but should be replaced by measured
# endpoint pixels after the fixed camera/pipe installation is complete.
PIPE_LENGTH_CM = 25.0
DEFAULT_PIPE_CENTER_X = FRAME_WIDTH / 2
DEFAULT_PIPE_AXIS_Y = FRAME_HEIGHT / 2
ESTIMATED_PIXELS_PER_CM = CURRENT_FX_PIXEL / CAMERA_TO_PIPE_CM
ESTIMATED_PIPE_SPAN_PX = ESTIMATED_PIXELS_PER_CM * PIPE_LENGTH_CM

PIPE_CALIBRATION_VALID = True
PIPE_CALIBRATION_ESTIMATED = True
PIPE_LEFT_X = DEFAULT_PIPE_CENTER_X - ESTIMATED_PIPE_SPAN_PX * 0.5
PIPE_LEFT_Y = 180.0
PIPE_RIGHT_X = DEFAULT_PIPE_CENTER_X + ESTIMATED_PIPE_SPAN_PX * 0.5
PIPE_RIGHT_Y = 180.0

# Set -1.0 if the required positive direction is right-to-left.
POSITION_SIGN = 1.0

# ---------- Hybrid tracker ----------
# A YOLO correction every two seconds costs only an occasional inference frame.
# It also runs immediately after repeated grayscale tracking failures.
YOLO_VERIFY_INTERVAL_MS = 2000
TRACK_FAILURES_BEFORE_YOLO = 3

TEMPLATE_MATCH_THRESHOLD = 0.56
TEMPLATE_SEARCH_STEP = 2
TEMPLATE_MIN_SIZE = 22
TEMPLATE_MAX_SIZE = 64
SEARCH_HALF_WIDTH = 80
SEARCH_HALF_HEIGHT = 24

# find_circles() internally uses edge/Hough evidence. It is deliberately a
# fallback instead of an every-frame operation, because template matching in a
# small one-dimensional search window should be much cheaper.
CIRCLE_THRESHOLD = 1800
CIRCLE_X_STRIDE = 2
CIRCLE_Y_STRIDE = 2
CIRCLE_RADIUS_MIN = 8
CIRCLE_RADIUS_MAX = 40
CIRCLE_RADIUS_STEP = 2

# Alpha-beta state is used to predict the next search window and reject jumps.
# The reported raw position still comes from the current image measurement.
STATE_ALPHA = 0.82
STATE_BETA = 0.12
MAX_MEASUREMENT_JUMP_PX = 70.0

DISPLAY_INTERVAL_FRAMES = 3
REPORT_INTERVAL_MS = 1000
GC_INTERVAL_FRAMES = 60


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def resolve_kmodel_path():
    for path in KMODEL_SEARCH_PATHS:
        try:
            os.stat(path)
            print("[%s] model found: %s" % (CANDIDATE_ID, path))
            return path
        except OSError:
            pass

    print("[%s] no compatible KModel found." % CANDIDATE_ID)
    for path in KMODEL_SEARCH_PATHS:
        print(" ", path)
    raise OSError("steel-ball KModel missing")


def pipe_geometry():
    if PIPE_CALIBRATION_VALID:
        dx = PIPE_RIGHT_X - PIPE_LEFT_X
        dy = PIPE_RIGHT_Y - PIPE_LEFT_Y
        length_px = math.sqrt(dx * dx + dy * dy)
        if length_px <= 1.0:
            raise ValueError("invalid pipe endpoint calibration")
        return (
            PIPE_LEFT_X,
            PIPE_LEFT_Y,
            PIPE_RIGHT_X,
            PIPE_RIGHT_Y,
            length_px,
        )

    return (
        0.0,
        DEFAULT_PIPE_AXIS_Y,
        FRAME_WIDTH - 1.0,
        DEFAULT_PIPE_AXIS_Y,
        FRAME_WIDTH - 1.0,
    )


def pipe_y_at_x(x):
    left_x, left_y, right_x, right_y, unused_length = pipe_geometry()
    dx = right_x - left_x
    if abs(dx) < 1.0:
        return (left_y + right_y) * 0.5
    ratio = (x - left_x) / dx
    return left_y + ratio * (right_y - left_y)


def position_from_point(x, y):
    if not PIPE_CALIBRATION_VALID:
        return (
            POSITION_SIGN * (x - DEFAULT_PIPE_CENTER_X),
            None,
        )

    left_x, left_y, right_x, right_y, length_px = pipe_geometry()
    unit_x = (right_x - left_x) / length_px
    unit_y = (right_y - left_y) / length_px

    # Project the observed ball centre onto the calibrated pipe axis.
    along_px = (x - left_x) * unit_x + (y - left_y) * unit_y
    offset_px = POSITION_SIGN * (along_px - length_px * 0.5)
    offset_cm = offset_px * PIPE_LENGTH_CM / length_px
    return offset_px, offset_cm


def select_best_detection(result):
    if not result or not result[0]:
        return None

    boxes = result[0]
    scores = result[2]
    best = None
    best_score = -1.0

    for index in range(len(boxes)):
        box = boxes[index]
        score = float(scores[index])
        center_x = float(box[0]) + float(box[2]) * 0.5
        center_y = float(box[1]) + float(box[3]) * 0.5
        expected_y = pipe_y_at_x(center_x)

        # The pipe is fixed, so detections far outside its band are rejected.
        if abs(center_y - expected_y) > 90.0:
            continue

        if score > best_score:
            best_score = score
            best = (
                center_x,
                center_y,
                float(box[2]),
                float(box[3]),
                score,
            )

    return best


def bounded_roi(center_x, center_y, width, height):
    width = int(clamp(int(width), 2, FRAME_WIDTH))
    height = int(clamp(int(height), 2, FRAME_HEIGHT))
    x = int(round(center_x - width * 0.5))
    y = int(round(center_y - height * 0.5))
    x = int(clamp(x, 0, FRAME_WIDTH - width))
    y = int(clamp(y, 0, FRAME_HEIGHT - height))
    return (x, y, width, height)


def build_template(gray_frame, center_x, center_y, box_width, box_height):
    template_width = int(
        clamp(
            int(round(box_width * 0.82)),
            TEMPLATE_MIN_SIZE,
            TEMPLATE_MAX_SIZE,
        )
    )
    template_height = int(
        clamp(
            int(round(box_height * 0.82)),
            TEMPLATE_MIN_SIZE,
            TEMPLATE_MAX_SIZE,
        )
    )
    roi = bounded_roi(
        center_x,
        center_y,
        template_width,
        template_height,
    )
    return gray_frame.copy(roi=roi), roi


def template_measurement(gray_frame, template, predicted_x, predicted_y):
    template_width = template.width()
    template_height = template.height()

    search_width = max(
        template_width + 4,
        SEARCH_HALF_WIDTH * 2 + template_width,
    )
    search_height = max(
        template_height + 4,
        SEARCH_HALF_HEIGHT * 2 + template_height,
    )
    roi = bounded_roi(
        predicted_x,
        predicted_y,
        search_width,
        search_height,
    )

    match = gray_frame.find_template(
        template,
        TEMPLATE_MATCH_THRESHOLD,
        roi=roi,
        step=TEMPLATE_SEARCH_STEP,
        search=image.SEARCH_EX,
    )
    if match is None:
        return None

    return (
        float(match[0]) + float(match[2]) * 0.5,
        float(match[1]) + float(match[3]) * 0.5,
        float(match[2]),
        float(match[3]),
    )


def circle_measurement(gray_frame, predicted_x, predicted_y, expected_radius):
    search_width = SEARCH_HALF_WIDTH * 2
    search_height = max(96, SEARCH_HALF_HEIGHT * 2 + 48)
    roi = bounded_roi(
        predicted_x,
        predicted_y,
        search_width,
        search_height,
    )

    radius_min = int(
        clamp(
            expected_radius * 0.55,
            CIRCLE_RADIUS_MIN,
            CIRCLE_RADIUS_MAX - 2,
        )
    )
    radius_max = int(
        clamp(
            expected_radius * 1.55,
            radius_min + 2,
            CIRCLE_RADIUS_MAX,
        )
    )

    circles = gray_frame.find_circles(
        roi=roi,
        x_stride=CIRCLE_X_STRIDE,
        y_stride=CIRCLE_Y_STRIDE,
        threshold=CIRCLE_THRESHOLD,
        x_margin=8,
        y_margin=8,
        r_margin=6,
        r_min=radius_min,
        r_max=radius_max,
        r_step=CIRCLE_RADIUS_STEP,
    )

    best = None
    best_distance = 1000000.0
    for circle in circles:
        center_x = float(circle.x())
        center_y = float(circle.y())
        dx = center_x - predicted_x
        dy = center_y - predicted_y
        distance = dx * dx + 0.7 * dy * dy
        if distance < best_distance:
            best_distance = distance
            best = (
                center_x,
                center_y,
                float(circle.r()) * 2.0,
                float(circle.r()) * 2.0,
            )

    return best


class MotionState:
    def __init__(self):
        self.valid = False
        self.x = DEFAULT_PIPE_CENTER_X
        self.y = DEFAULT_PIPE_AXIS_Y
        self.velocity_x = 0.0
        self.last_update_ms = None

    def reset(self, x, y, now_ms):
        self.valid = True
        self.x = float(x)
        self.y = float(y)
        self.velocity_x = 0.0
        self.last_update_ms = now_ms

    def predict(self, now_ms):
        if not self.valid or self.last_update_ms is None:
            return self.x, self.y
        dt = time.ticks_diff(now_ms, self.last_update_ms) / 1000.0
        dt = clamp(dt, 0.0, 0.15)
        predicted_x = self.x + self.velocity_x * dt
        predicted_x = clamp(predicted_x, 0.0, FRAME_WIDTH - 1.0)
        # Prediction is only for the next search ROI. Keep the last measured y;
        # snapping it to the estimated pipe axis made a lost target appear as
        # a real cross jumping onto the green centre axis.
        predicted_y = self.y
        return predicted_x, predicted_y

    def update(self, measured_x, measured_y, now_ms):
        if not self.valid or self.last_update_ms is None:
            self.reset(measured_x, measured_y, now_ms)
            return True

        dt = time.ticks_diff(now_ms, self.last_update_ms) / 1000.0
        dt = clamp(dt, 0.001, 0.15)
        predicted_x = self.x + self.velocity_x * dt
        innovation = measured_x - predicted_x

        allowed_jump = (
            MAX_MEASUREMENT_JUMP_PX
            + abs(self.velocity_x) * dt * 0.5
        )
        if abs(innovation) > allowed_jump:
            return False

        self.x = predicted_x + STATE_ALPHA * innovation
        self.y = measured_y
        self.velocity_x = (
            self.velocity_x
            + STATE_BETA * innovation / dt
        )
        self.last_update_ms = now_ms
        return True


def draw_debug(
    osd_img,
    state,
    raw_x,
    raw_y,
    source,
    loop_fps,
    fresh_fps,
    offset_px,
    offset_cm,
    measurement_valid,
):
    osd_img.clear()

    left_x, left_y, right_x, right_y, unused_length = pipe_geometry()
    scale_x = LCD_WIDTH / FRAME_WIDTH
    scale_y = LCD_HEIGHT / FRAME_HEIGHT

    draw_left_x = int(left_x * scale_x)
    draw_left_y = int(left_y * scale_y)
    draw_right_x = int(right_x * scale_x)
    draw_right_y = int(right_y * scale_y)
    osd_img.draw_line(
        draw_left_x,
        draw_left_y,
        draw_right_x,
        draw_right_y,
        color=(255, 0, 255, 0),
        thickness=2,
    )

    if PIPE_CALIBRATION_VALID:
        center_x = (PIPE_LEFT_X + PIPE_RIGHT_X) * 0.5
    else:
        center_x = DEFAULT_PIPE_CENTER_X
    draw_center_x = int(center_x * scale_x)
    osd_img.draw_line(
        draw_center_x,
        0,
        draw_center_x,
        LCD_HEIGHT - 1,
        color=(255, 255, 255, 0),
        thickness=2,
    )

    if measurement_valid:
        draw_x = int(raw_x * scale_x)
        draw_y = int(raw_y * scale_y)
        osd_img.draw_cross(
            draw_x,
            draw_y,
            color=(255, 255, 0, 0),
            size=12,
            thickness=3,
        )

    if not measurement_valid:
        position_text = "BALL LOST - NO POSITION"
    elif offset_cm is None:
        position_text = "%+.1fpx  CM UNCAL" % offset_px
    elif PIPE_CALIBRATION_ESTIMATED:
        position_text = "%+.1fpx  %+.2fcm EST" % (
            offset_px,
            offset_cm,
        )
    else:
        position_text = "%+.1fpx  %+.2fcm" % (offset_px, offset_cm)

    osd_img.draw_string_advanced(
        8,
        8,
        22,
        "%s LOOP %.1f FRESH %.1f" % (
            source,
            loop_fps,
            fresh_fps,
        ),
        color=(255, 0, 255, 0),
    )
    osd_img.draw_string_advanced(
        8,
        34,
        22,
        position_text,
        color=(255, 0, 255, 0),
    )

    Display.show_image(
        osd_img,
        0,
        0,
        Display.LAYER_OSD1,
    )


def main():
    os.exitpoint(os.EXITPOINT_ENABLE)

    sensor = None
    yolo = None
    template = None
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

        # Channel 0 is debug video only. It is not used for control position.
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

        # Channel 1 supplies fresh grayscale frames for the high-rate tracker.
        sensor.set_framesize(
            width=FRAME_WIDTH,
            height=FRAME_HEIGHT,
            chn=CAM_CHN_ID_1,
        )
        sensor.set_pixformat(
            Sensor.GRAYSCALE,
            chn=CAM_CHN_ID_1,
        )

        # Channel 2 is touched only by low-rate YOLO reacquisition.
        sensor.set_framesize(
            width=FRAME_WIDTH,
            height=FRAME_HEIGHT,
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
        yolo.config_preprocess()

        sensor.run()
        sensor_started = True

        state = MotionState()
        expected_box_width = 40.0
        expected_box_height = 40.0
        tracking_failures = TRACK_FAILURES_BEFORE_YOLO
        last_yolo_ms = time.ticks_add(
            time.ticks_ms(),
            -YOLO_VERIFY_INTERVAL_MS,
        )

        total_loops = 0
        report_loops = 0
        report_fresh = 0
        track_calls = 0
        track_time_us = 0
        yolo_time_us = 0
        yolo_calls = 0
        last_report_ms = time.ticks_ms()
        shown_loop_fps = 0.0
        shown_fresh_fps = 0.0

        raw_x = DEFAULT_PIPE_CENTER_X
        raw_y = DEFAULT_PIPE_AXIS_Y
        source = "WAIT"
        offset_px = 0.0
        offset_cm = None

        print("[%s] hybrid 1-D tracker started" % CANDIDATE_ID)
        print("Model:", kmodel_path)
        print(
            "camera_to_pipe=%.1fcm frame=%dx%d"
            % (CAMERA_TO_PIPE_CM, FRAME_WIDTH, FRAME_HEIGHT)
        )
        if PIPE_CALIBRATION_VALID:
            calibration_length = pipe_geometry()[4]
            if PIPE_CALIBRATION_ESTIMATED:
                calibration_source = "FOCAL_ESTIMATE"
            else:
                calibration_source = "MEASURED_ENDPOINTS"
            print(
                "pipe calibration: %s %.2fpx/cm "
                "left=(%.2f,%.2f) right=(%.2f,%.2f)"
                % (
                    calibration_source,
                    calibration_length / PIPE_LENGTH_CM,
                    PIPE_LEFT_X,
                    PIPE_LEFT_Y,
                    PIPE_RIGHT_X,
                    PIPE_RIGHT_Y,
                )
            )
        else:
            print(
                "CM disabled: set both 25cm pipe endpoints and "
                "PIPE_CALIBRATION_VALID=True"
            )

        while True:
            os.exitpoint()
            now_ms = time.ticks_ms()

            need_yolo = (
                (not state.valid)
                or (tracking_failures >= TRACK_FAILURES_BEFORE_YOLO)
                or (
                    time.ticks_diff(now_ms, last_yolo_ms)
                    >= YOLO_VERIFY_INTERVAL_MS
                )
            )
            fresh_measurement = False

            if need_yolo:
                yolo_frame = sensor.snapshot(chn=CAM_CHN_ID_2)
                yolo_array = yolo_frame.to_numpy_ref()
                yolo_start_us = time.ticks_us()
                yolo_result = yolo.run(yolo_array)
                yolo_time_us += time.ticks_diff(
                    time.ticks_us(),
                    yolo_start_us,
                )
                yolo_calls += 1
                detection = select_best_detection(yolo_result)
                last_yolo_ms = time.ticks_ms()

                if detection is not None:
                    raw_x = detection[0]
                    raw_y = detection[1]
                    expected_box_width = detection[2]
                    expected_box_height = detection[3]
                    state.reset(raw_x, raw_y, last_yolo_ms)
                    tracking_failures = 0
                    source = "YOLO"
                    fresh_measurement = True

                    gray_frame = sensor.snapshot(chn=CAM_CHN_ID_1)
                    old_template = template
                    template, unused_roi = build_template(
                        gray_frame,
                        raw_x,
                        raw_y,
                        expected_box_width,
                        expected_box_height,
                    )
                    if old_template is not None:
                        del old_template
                    del gray_frame
                else:
                    source = "YOLO_LOST"
                    tracking_failures += 1

                del yolo_result
                del yolo_array
                del yolo_frame

            else:
                gray_frame = sensor.snapshot(chn=CAM_CHN_ID_1)
                predicted_x, predicted_y = state.predict(now_ms)

                track_start_us = time.ticks_us()
                measurement = None
                if template is not None:
                    measurement = template_measurement(
                        gray_frame,
                        template,
                        predicted_x,
                        predicted_y,
                    )
                    if measurement is not None:
                        source = "TEMPLATE"

                if measurement is None:
                    expected_radius = (
                        expected_box_width + expected_box_height
                    ) * 0.25
                    measurement = circle_measurement(
                        gray_frame,
                        predicted_x,
                        predicted_y,
                        expected_radius,
                    )
                    if measurement is not None:
                        source = "CIRCLE"

                track_time_us += time.ticks_diff(
                    time.ticks_us(),
                    track_start_us,
                )
                track_calls += 1

                if measurement is not None:
                    raw_x = measurement[0]
                    raw_y = measurement[1]
                    accepted = state.update(raw_x, raw_y, now_ms)
                    if accepted:
                        tracking_failures = 0
                        fresh_measurement = True

                        if source == "CIRCLE":
                            expected_box_width = measurement[2]
                            expected_box_height = measurement[3]
                            old_template = template
                            template, unused_roi = build_template(
                                gray_frame,
                                raw_x,
                                raw_y,
                                expected_box_width,
                                expected_box_height,
                            )
                            if old_template is not None:
                                del old_template
                    else:
                        source = "REJECT"
                        tracking_failures += 1
                else:
                    source = "PRED_ONLY"
                    tracking_failures += 1

                del gray_frame

            if fresh_measurement:
                report_fresh += 1
                offset_px, offset_cm = position_from_point(raw_x, raw_y)
            else:
                # Never expose a search prediction as a measured position.
                offset_px = None
                offset_cm = None

            total_loops += 1
            report_loops += 1

            if total_loops % DISPLAY_INTERVAL_FRAMES == 0:
                draw_debug(
                    osd_img,
                    state,
                    raw_x,
                    raw_y,
                    source,
                    shown_loop_fps,
                    shown_fresh_fps,
                    offset_px,
                    offset_cm,
                    fresh_measurement,
                )

            if total_loops % GC_INTERVAL_FRAMES == 0:
                gc.collect()

            now_ms = time.ticks_ms()
            elapsed_ms = time.ticks_diff(now_ms, last_report_ms)
            if elapsed_ms >= REPORT_INTERVAL_MS:
                shown_loop_fps = report_loops * 1000.0 / elapsed_ms
                shown_fresh_fps = report_fresh * 1000.0 / elapsed_ms

                if track_calls > 0:
                    average_track_ms = (
                        track_time_us / track_calls / 1000.0
                    )
                else:
                    average_track_ms = 0.0

                if yolo_calls > 0:
                    average_yolo_ms = (
                        yolo_time_us / yolo_calls / 1000.0
                    )
                else:
                    average_yolo_ms = 0.0

                if not fresh_measurement:
                    position_text = "pos=LOST"
                elif offset_cm is None:
                    position_text = "pos=%+.1fpx cm=UNCAL" % offset_px
                elif PIPE_CALIBRATION_ESTIMATED:
                    position_text = (
                        "pos=%+.1fpx/%+.2fcm_EST"
                        % (offset_px, offset_cm)
                    )
                else:
                    position_text = (
                        "pos=%+.1fpx/%+.2fcm" % (offset_px, offset_cm)
                    )

                print(
                    "[%s] loop=%.1ffps fresh=%.1ffps "
                    "track=%.2fms yolo=%.2fms calls=%d src=%s %s"
                    % (
                        CANDIDATE_ID,
                        shown_loop_fps,
                        shown_fresh_fps,
                        average_track_ms,
                        average_yolo_ms,
                        yolo_calls,
                        source,
                        position_text,
                    )
                )

                report_loops = 0
                report_fresh = 0
                track_calls = 0
                track_time_us = 0
                yolo_time_us = 0
                yolo_calls = 0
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

        template = None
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
