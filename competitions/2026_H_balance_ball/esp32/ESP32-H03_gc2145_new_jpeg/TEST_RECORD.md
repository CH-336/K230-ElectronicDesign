# ESP32-H03 实机测试记录

状态：`BOOT-TESTED / STREAM NOT YET RUN`

## 固件

- Arduino core：3.3.11
- JPEG组件：Espressif esp_new_jpeg 0.5.0
- 分辨率：480x320
- 输入：GC2145 YUV422
- 输出：JPEG 4:2:0，质量60
- XCLK：20 MHz
- 缓冲：PSRAM双缓冲、最新帧

## 结果

- 冷启动：成功，识别GC2145和8 MB PSRAM
- 热点：成功启动`ESP32-H-VIDEO`，尚未记录客户端连接
- 实际帧率：
- 码率：
- 采集耗时：
- 输入复制耗时：
- 编码耗时：
- 发送耗时：
- 清晰度：
- 主观延迟：
- 10分钟稳定性：
- 录像与回放：

## 结论

`CANDIDATE / HARDWARE-TESTED / TESTED-BUT-UNSTABLE / STOPPED`
