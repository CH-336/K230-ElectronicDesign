# K230-H-YOLO11-02 新钢球模型转换归档

状态：已完成主机端ONNX检查、nncase 2.9.0转换和真实K230单图片加载初测。
不替换当前已实机运行的`K230-H-YOLO11-01`。

## 源模型检查

- 来源：`maixcam_convert_workspace_yolo11`；
- 真正的源模型：`rectangle_center_yolo11.onnx`；
- SHA256：`4C8A44519205411984D4FD3B6AED23644FA6005F8248642C4A436824EF5F2309`；
- Ultralytics：8.4.96，YOLO11n detect；
- ONNX：IR 7，opset 12，静态输入`float32[1,3,320,320]`；
- 输出：`float32[1,5,2100]`，即4个框参数加1个类别分数；
- ONNX元数据类别名是`rectangle`，但校准图片内容是钢球。运行代码可把0号类
  显示为`steel_ball`，不影响输出结构。

原目录中的`convert_int8.sh`和`convert_bf16.sh`面向MaixCAM的CV181x处理器，
产物是`.cvimodel`，不能直接给CanMV K230使用。本目录重新采用官方nncase
2.9.0、目标`k230`生成`.kmodel`。

## 转换参数

- nncase/nncase-kpu：2.9.0；
- 激活与权重：UInt8 PTQ；
- 校准方法：NoClip；
- 校准集：提供图片排序后的前20张；
- KModel输入：Uint8 NCHW `[1,3,320,320]`；
- 内置预处理：RGB，`(pixel - 0) / 255`；
- letterbox填充值：114。

校准张量由`build_calibration_dataset.py`生成，格式为nncase CLI可读取的
`input_0_N.bin`，数据类型为uint8、布局为NCHW。

## 当前产物和主机验证

- KModel：`rectangle_center_yolo11_uint8_320.kmodel`；
- 大小：3,031,336字节；
- SHA256：`989EF10F814E49A5F1BF2939189B156D217EF5993DE3040B7B91A79A58E65455`；
- nncase CLI正常结束并生成KModel，完整标准输出和错误输出分别保存在
  `conversion_stdout.log`与`conversion_stderr.log`；
- ONNX结构检查通过；
- `test.jpg`经过ONNX Runtime推理后输出`[1,5,2100]`，置信度0.25和NMS 0.45
  下得到5个检测框，与图中的5颗钢球一致；
- 预览图：`onnx_test_result.jpg`；
- 数值结果：`onnx_test_result.txt`。

这证明源ONNX和后处理结构正常，也证明nncase编译流程完成，但不等于KModel已经
在摄像头实时输入、图传并行和运动场景下完成验证。

## K230实机单图片初测

- 测试日期：2026-07-29；
- 固件：CanMV `v1.8-23-g27f7963`，`k230_canmv_lckfb with K230`；
- 测试脚本：`K230_picture_smoke_test.py`；
- KModel成功加载并完成推理；
- 返回5个检测框，类别均为0；
- 置信度：3个`0.7490234`、2个`0.6953125`；
- 详细串口结果：`K230_hardware_smoke_result.txt`。

因此，本候选可以标记为“真实K230单图片加载初测通过”。摄像头实时识别、实际
帧率、快速运动稳定性以及与RTSP图传并行运行仍未测试。

## 摄像头动态测试

`K230_camera_yolo_fps_test.py`用于下一阶段的纯YOLO动态测试。它只启用：

- 摄像头640×360取帧；
- 320×320 YOLO11推理；
- ST7701 800×480小屏原始画面、检测框和FPS叠加；
- 每秒一次串口性能统计。

脚本不启用Wi-Fi、RTSP、卡尔曼滤波或电机控制。串口中的`FPS`是包含取帧、推理、
画框和小屏刷新的整环帧率，`infer`是每帧YOLO推理的平均耗时。模型仍放在
`/sdcard/stellball_v2/rectangle_center_yolo11_uint8_320.kmodel`。

## K230最小验证

1. 在SD卡建立`/sdcard/stellball_v2/`；
2. 复制KModel、`test.jpg`和`K230_picture_smoke_test.py`；
3. 在CanMV IDE运行图片测试脚本；
4. 本项已通过：模型成功返回5个合理钢球框；
5. 下一步单独派生H系列候选接入摄像头和RTSP，不能直接覆盖H06。

## 运行边界

当前只能标记为“真实K230单图片加载初测通过”。在K230上完成摄像头实时钢球识别、
速度、稳定性和图传并行测试前，不能称为完整硬件验证成功。H01-H07现有代码和
旧模型均保持不变。
