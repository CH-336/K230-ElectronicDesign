# ESP32-H01 实机测试记录

状态：`PARTIAL HARDWARE TEST / PERFORMANCE NOT ACCEPTED`

## 硬件

- 日期：2026-07-30
- ESP32-S3 revision：v0.2
- Flash：8 MB，DIO
- PSRAM：启动日志报告7 MB可用
- 摄像头PID：GC2145，`0x2145`
- USB电源：CH340 USB连接
- 接收设备：用户实际接收设备，型号未记录
- 浏览器：未记录

## 固件

- Arduino CLI：1.5.1
- ESP32 Arduino core：Espressif 2.0.11
- 分辨率：320x240
- 原生/软件JPEG：GC2145 RGB565采集，软件JPEG
- 固件SHA256：`CAD1BA074D430A3963C7552BE16B59BB1F323E202B4079A4268F919FD3F7E52F`

## 结果

- 冷启动：成功，识别8 MB Flash、7 MB PSRAM和GC2145
- 热点连接：成功，`ESP32-H-VIDEO`
- 平均帧率：约7-8 fps；六个统计窗口为7.1-8.3 fps
- 平均码率：约0.22-0.26 Mbit/s
- 软件JPEG耗时：约64.8-68.0 ms/帧
- 端到端延迟：未做秒表定量；用户主观确认比原厂固件低
- 10分钟断流次数：未测试
- 画面水纹：未记录
- 温度：未记录
- 录像与回放：未测试

## 结论

`PARTIAL HARDWARE TEST / PERFORMANCE NOT ACCEPTED`

热点、HTTP MJPEG和实机出图链路成立，但用户确认画面卡顿且清晰度不足。
当前仅约0.25 Mbit/s，说明无线吞吐不是主要限制；GC2145不输出原生JPEG，
每帧约65-68 ms的软件压缩才是主要瓶颈。继续直接提高分辨率会进一步降低
帧率，不能把此硬件组合提升到1K 60 fps。
