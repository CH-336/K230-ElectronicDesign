"""
K230-H-YOLO11-02 picture smoke test.

Copy this script, test.jpg, and rectangle_center_yolo11_uint8_320.kmodel
to /sdcard/stellball_v2/ before running it in CanMV IDE.
"""

from libs.YOLO import YOLO11
from libs.Utils import *
import gc


IMAGE_PATH = "/sdcard/stellball_v2/test.jpg"
KMODEL_PATH = "/sdcard/stellball_v2/rectangle_center_yolo11_uint8_320.kmodel"
LABELS = {0: "steel_ball"}
MODEL_INPUT_SIZE = [320, 320]
CONFIDENCE_THRESHOLD = 0.25
NMS_THRESHOLD = 0.45


image_data, original_image = read_image(IMAGE_PATH)
rgb888p_size = [image_data.shape[2], image_data.shape[1]]

yolo = YOLO11(
    task_type="detect",
    mode="image",
    kmodel_path=KMODEL_PATH,
    labels=LABELS,
    rgb888p_size=rgb888p_size,
    model_input_size=MODEL_INPUT_SIZE,
    conf_thresh=CONFIDENCE_THRESHOLD,
    nms_thresh=NMS_THRESHOLD,
    max_boxes_num=20,
    debug_mode=0,
)

try:
    yolo.config_preprocess()
    result = yolo.run(image_data)
    yolo.draw_result(result, original_image)
    print("[K230-H-YOLO11-02] result:", result)
finally:
    yolo.deinit()
    gc.collect()

