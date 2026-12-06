# H08O 钢球模型

本目录附 `.pt`、`.onnx` 和可直接部署的 `.kmodel`。将 `steel_ball_yolo11n_roi_uint8_320x96.kmodel` 复制到 SD 卡根目录，改名为 `steel_ball_roi_320x96.kmodel`。在 CanMV IDE 打开 `../../candidates/K230-H08O_bilateral_calibrated_rtsp_offline_uart2.py`，先设置示例热点名和至少 8 位的新密码。图像输入 1×3×96×320，类别 0 为钢球。请先离线观察识别，再连接电控。

比赛模型 SHA-256：`A5A5371837B9E506F06AE3D0D9FEA1C005C8D562F5672EDBED2C246399A995D7`。KModel 保留原字节；ONNX 仅替换训练来源元数据，计算图未变；PT 仅匿名化训练参数中的目录。训练以 Ultralytics YOLO11n 为起点；模型遵循上游 AGPL-3.0 条款，不适用根目录 MIT。训练历史可查 `training/steel_ball_video` 和根目录 `artifacts/h_ball_pilot_training_20260730`。原始素材包含外部商品截图，不附图；直接部署无需训练集，重新训练或量化须自备有权使用的图片，不能保证逐字节重建。
