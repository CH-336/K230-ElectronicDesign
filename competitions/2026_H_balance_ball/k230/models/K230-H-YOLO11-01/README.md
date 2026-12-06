# K230-H-YOLO11-01 钢球检测模型

## 来源与状态

- 原始包：`<DOWNLOADS>\11023.tar`
- 归档日期：2026-07-29
- 模型：YOLO11n detect，320×320输入
- 模型文件：`yolo11n_det_320.kmodel`
- 模型SHA256：
  `E59143D8E1B98A4E2C4C72F9CBAF0F53D9156A56DBF856158AEF29BD451161F7`
- 用户实机反馈：摄像头识别约30 FPS，识别效果可用
- 未验证：固定装车相机、运动钢球、图传并行、长时间运行和闭环控制

本目录保留训练平台生成的原始模型、摄像头示例、图片示例和验证图片。
后续功能代码必须另建稳定编号候选，不直接覆盖这些原始文件。

## 当前示例参数

- `rgb888p_size = [640, 360]`
- `model_input_size = [320, 320]`
- `confidence_threshold = 0.6`
- `nms_threshold = 0.45`
- 当前显示模式：3.5寸LCD，`display_size = [800, 480]`

## 坐标注意事项

当前官方`libs/YOLO.py`中，YOLO11在`mode="video"`时返回：

```text
res = [boxes, class_ids, scores]
boxes[i] = [x, y, width, height]
```

返回框使用`display_size`坐标，不是`rgb888p_size`坐标。因此当前示例中的
画面横向中心是`x=400`，不是`x=320`。钢球横向中心为：

```text
x_ball = box_x + box_width / 2
error_px = x_ball - pipe_center_x
```

正式位置候选应统一坐标系、选择最高可信且最接近上一帧的检测框，并输出
时间戳、置信度和丢球状态。不要把YOLO框坐标直接转换为步进脉冲。

