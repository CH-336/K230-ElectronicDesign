# ESP32-H01 纯图传低延迟候选

状态：`PARTIAL HARDWARE TEST / 延迟改善，但帧率与分辨率未达要求`

> **最终结论（2026-12-06 仓库所有者确认）：ESP32 图传方案效果不好，最终未选用。**
> 2026 H 题比赛的图传主线始终是 **K230 + H.264 RTSP**。本目录仅作技术探索留档，
> 不是推荐复现起点。ESP32-H01–H04 全部属于未选用的备选分支。

本候选只完成：

```text
摄像头 -> ESP32-S3 -> HTTP MJPEG -> 2.4 GHz热点 -> 手机/平板浏览器
```

不识别钢球，不输出坐标，不连接STM32或K230，不控制任何电机。

## 已确认硬件

- USB串口：CH340，当前为`COM3`；
- SoC：ESP32-S3 revision 0.2；
- Flash：8 MB、DIO/quad；
- 摄像头总线引脚来自卖家例程和原理图；
- 原厂固件能创建`192.168.5.1`热点并出图，但用户实测分辨率、延迟和
  帧率均不满足需求；
- 实际启动日志已确认摄像头为GC2145（PID `0x2145`），没有原生JPEG输出；
- 本候选已成功写入并通过实机出图测试，320x240约7.1-8.3 fps。

## 默认连接

```text
热点：ESP32-H-VIDEO
密码：CHANGE_ME_PASSWORD
控制页：http://192.168.5.1/
直接流：http://192.168.5.1:81/stream
串口：115200 8N1
```

默认采用`320x240`低延迟档。画面链路稳定后，才把
`LOW_LATENCY_PROFILE`改为`false`编译`640x480`清晰度档。

## 低延迟策略

- OV2640等原生JPEG传感器：PSRAM双缓冲、`CAMERA_GRAB_LATEST`；
- GC2145等无原生JPEG传感器：RGB565单缓冲、发送前软件JPEG编码；
- 最多一个热点客户端和一个推流连接；
- HTTP禁止缓存；
- 流socket开启`TCP_NODELAY`；
- 浏览器直接显示流，不做识别、叠加或SD卡写入；
- 每5秒报告实际帧率、码率、软件JPEG耗时和错误数。

GC2145没有原生JPEG输出。如果首次日志确认是GC2145，软件压缩耗时将成为
主要性能上限；必须以串口中的`encode=...ms`和实际延迟决定是否保留本方案。

## 编译参数

使用官方Arduino CLI 1.5.1和Espressif Arduino core 2.0.11：

```powershell
arduino-cli compile `
  --fqbn "esp32:esp32:esp32s3:FlashMode=dio,FlashSize=8M,PartitionScheme=default_8MB,PSRAM=opi,USBMode=hwcdc,CDCOnBoot=default" `
  --export-binaries `
  ESP32-H01_mjpeg_ap_only
```

当前板使用外置CH340串口，因此必须保持`CDCOnBoot=default`，让`Serial`
继续走UART0/CH340。烧录仍通过实际出现的COM口完成。

## 首次硬件测试

原厂8 MB Flash已经完整读取并保存，详细哈希、写入和恢复命令见
`FLASHING.md`。之后：

1. 只连接摄像头和USB，暂不安装到小车；
2. 写入候选，打开115200串口；
3. 保存完整启动日志，重点记录`Detected camera`、PSRAM容量和camera mode；
4. 手机/平板只连接`ESP32-H-VIDEO`；
5. 先打开控制页，再测试直接流；
6. 观察至少5个`STREAM`统计窗口；
7. 用同屏秒表测延迟，并与原厂固件比较；
8. 如果启动失败或性能更差，立即恢复原厂Flash或原厂合并固件。

## 证据标签

- 原厂固件：实机可出图，但性能不达标；
- 本候选：官方ESP32 Arduino 2.0.11主机编译、写入、启动、热点和浏览器出图均已通过；
- 用户主观反馈较原厂固件延迟降低，但画面仍卡顿且分辨率不足；
- 串口实测320x240约7.1-8.3 fps、0.22-0.26 Mbit/s，软件JPEG编码约64.8-68.0 ms/帧；
- 当前瓶颈是GC2145 RGB565到JPEG的软件压缩，不是Wi-Fi带宽；
- 尚未完成10分钟稳定性、精确端到端延迟、录像和回放测试。
