"""K230-V11: recognize one fixed-ROI seven-segment digit.

This is for a seven-segment display, not arbitrary printed/handwritten OCR.
Tune DIGIT_ROI, DARK_SEGMENTS, PIXEL_THRESHOLD, and OCCUPANCY_THRESHOLD.
"""

import gc
import os
import time

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


IMAGE_WIDTH = 480
IMAGE_HEIGHT = 320
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_X = (DISPLAY_WIDTH - IMAGE_WIDTH) // 2
DISPLAY_Y = (DISPLAY_HEIGHT - IMAGE_HEIGHT) // 2

DIGIT_ROI = (190, 70, 100, 180)
DARK_SEGMENTS = True
PIXEL_THRESHOLD = 100
OCCUPANCY_THRESHOLD = 0.45
STATUS_MS = 1000

# Segment order: A B C D E F G
DIGIT_PATTERNS = {
    (1, 1, 1, 1, 1, 1, 0): 0,
    (0, 1, 1, 0, 0, 0, 0): 1,
    (1, 1, 0, 1, 1, 0, 1): 2,
    (1, 1, 1, 1, 0, 0, 1): 3,
    (0, 1, 1, 0, 0, 1, 1): 4,
    (1, 0, 1, 1, 0, 1, 1): 5,
    (1, 0, 1, 1, 1, 1, 1): 6,
    (1, 1, 1, 0, 0, 0, 0): 7,
    (1, 1, 1, 1, 1, 1, 1): 8,
    (1, 1, 1, 1, 0, 1, 1): 9,
}


def segment_rois(roi):
    x, y, width, height = roi
    horizontal_w = int(width * 0.55)
    horizontal_h = max(3, int(height * 0.07))
    vertical_w = max(3, int(width * 0.10))
    vertical_h = int(height * 0.28)
    center_x = x + width // 2
    center_y = y + height // 2
    left_x = x + int(width * 0.12)
    right_x = x + int(width * 0.78)
    top_y = y + int(height * 0.08)
    upper_y = y + int(height * 0.18)
    lower_y = y + int(height * 0.55)
    bottom_y = y + int(height * 0.85)
    return (
        (center_x - horizontal_w // 2, top_y, horizontal_w, horizontal_h),       # A
        (right_x, upper_y, vertical_w, vertical_h),                              # B
        (right_x, lower_y, vertical_w, vertical_h),                              # C
        (center_x - horizontal_w // 2, bottom_y, horizontal_w, horizontal_h),    # D
        (left_x, lower_y, vertical_w, vertical_h),                               # E
        (left_x, upper_y, vertical_w, vertical_h),                               # F
        (center_x - horizontal_w // 2, center_y, horizontal_w, horizontal_h),    # G
    )


def sample_occupancy(gray, roi):
    x, y, width, height = roi
    active = 0
    total = 0
    for py in range(y, y + height, 2):
        for px in range(x, x + width, 2):
            value = gray.get_pixel(px, py)
            is_active = value < PIXEL_THRESHOLD if DARK_SEGMENTS else value > PIXEL_THRESHOLD
            if is_active:
                active += 1
            total += 1
    return active / max(1, total)


def recognize_digit(gray):
    occupancies = []
    states = []
    rois = segment_rois(DIGIT_ROI)
    for roi in rois:
        occupancy = sample_occupancy(gray, roi)
        occupancies.append(occupancy)
        states.append(1 if occupancy >= OCCUPANCY_THRESHOLD else 0)
    return DIGIT_PATTERNS.get(tuple(states), None), tuple(states), occupancies, rois


def run():
    sensor = None
    sensor_running = False
    display_ready = False
    media_ready = False
    clock = time.clock()
    last_report = time.ticks_ms()

    try:
        sensor = Sensor()
        sensor.reset()
        sensor.set_framesize(width=IMAGE_WIDTH, height=IMAGE_HEIGHT)
        sensor.set_pixformat(Sensor.RGB888)
        Display.init(Display.ST7701, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT,
                     fps=60, to_ide=False)
        display_ready = True
        MediaManager.init()
        media_ready = True
        sensor.run()
        sensor_running = True
        print("K230-V11 SEVEN SEGMENT CANDIDATE START")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            gray = img.to_grayscale(copy=True)
            try:
                digit, states, occupancies, rois = recognize_digit(gray)
            finally:
                del gray

            img.draw_rectangle(DIGIT_ROI[0], DIGIT_ROI[1], DIGIT_ROI[2], DIGIT_ROI[3],
                               color=(255, 255, 0), thickness=2)
            for index in range(len(rois)):
                roi = rois[index]
                color = (0, 255, 0) if states[index] else (100, 100, 100)
                img.draw_rectangle(roi[0], roi[1], roi[2], roi[3], color=color, thickness=1)

            status = "DIGIT:%s SEG:%s" % (str(digit) if digit is not None else "?", repr(states))
            img.draw_string_advanced(4, 4, 17, "FPS:%.1f %s" % (clock.fps(), status),
                                     color=(255, 0, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f STATUS:%s OCC:%s" %
                      (clock.fps(), status, repr(occupancies)))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V11 ERROR:", repr(exc))
    finally:
        if sensor_running:
            sensor.stop()
        if display_ready:
            Display.deinit()
        if media_ready:
            MediaManager.deinit()
        gc.collect()
        print("Cleanup complete")


if __name__ == "__main__":
    run()

