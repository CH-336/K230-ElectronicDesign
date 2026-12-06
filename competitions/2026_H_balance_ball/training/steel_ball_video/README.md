# H题钢球视频数据集与本地训练

状态：本地工具链已部署并完成GPU自检；尚未接收本轮正式视频。

## 当前选择

- 主模型：`YOLO11n detect`
- 输入尺寸：`320 × 320`
- 类别：`0: steel_ball`
- 训练显卡：RTX 4060 Laptop GPU，8 GB
- 隔离环境：`<VENV_PATH>`
- Python：3.11.9
- PyTorch：2.11.0 + CUDA 12.8
- Ultralytics：8.4.96
- FFmpeg：8.1.2

YOLO11n是当前主线，因为现有K230模型、`libs.YOLO.YOLO11`后处理、H03至H07
代码和真实硬件帧率都已有证据。YOLO26n保留为后续同数据集A/B实验，不先替换
已跑通的YOLO11链路。

## 目录

```text
steel_ball_video/
├─ raw_videos/                 # 原始MP4，按train/val/test放置
├─ dataset/
│  ├─ images/train|val|test/   # 抽帧图片
│  └─ labels/train|val|test/   # YOLO标签
├─ manifests/
│  ├─ recording_manifest.csv   # 视频用途和抽帧率
│  └─ frames_manifest.csv      # 脚本生成的帧来源记录
├─ scripts/
│  ├─ check_environment.py
│  ├─ prepare_video_dataset.py
│  ├─ auto_label_frames.py
│  └─ train_yolo11.py
└─ runs/                       # 训练结果，不进入Git
```

## 录制规则

使用K230固定安装后的原始RTSP画面，不使用带检测框的录制画面。建议H.264 MP4，
每段20至40秒。文件名必须唯一，且在`recording_manifest.csv`中指定唯一split。

同一段视频的帧禁止跨越train、val和test。验证集和测试集必须重新录制，不从训练
视频裁切。普通运动默认4 FPS抽帧，快速、换向和运动模糊视频默认8 FPS抽帧。

## 使用

新终端中可以直接使用完整解释器路径：

```powershell
<VENV_PATH>\Scripts\python.exe `
  scripts\check_environment.py
```

把MP4放到`raw_videos/train`、`raw_videos/val`或`raw_videos/test`，并更新清单，
然后执行：

```powershell
<VENV_PATH>\Scripts\python.exe `
  scripts\prepare_video_dataset.py
```

如果有旧的`.pt`或兼容`.onnx`模型，可先自动预标注：

```powershell
<VENV_PATH>\Scripts\python.exe `
  scripts\auto_label_frames.py --model "模型路径" --confidence 0.35
```

自动标签必须人工复核，尤其是快速球、反光、端点、无球和低置信度帧。完成复核后
训练：

```powershell
<VENV_PATH>\Scripts\python.exe `
  scripts\train_yolo11.py
```

输出主权重位于`runs/<运行名>/weights/best.pt`。获得`best.pt`后再单独导出ONNX、
量化和转换KModel，不能把“本机训练成功”写成“K230实机成功”。

