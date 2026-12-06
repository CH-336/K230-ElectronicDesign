# ESP32-H04 实机测试记录

状态：`BOOT-TESTED / PLAYBACK NOT YET TESTED`

## 固件

- Arduino core：3.3.11
- JPEG组件：Espressif esp_new_jpeg 0.6.1
- RTSP组件：ESP32-RTSPServer 1.3.5，本地RFC 2435修正版
- 摄像头：GC2145
- 分辨率：480x320
- 编码：JPEG 4:2:0，质量60
- 地址：`rtsp://192.168.5.1/a`

## 待验证

- [ ] Onvier打开RTSP画面
- [ ] VLC打开RTSP画面
- [ ] 连续动态画面而非第一帧静止
- [ ] 连续6个五秒统计窗口
- [ ] 主观延迟、清晰度和卡顿
- [ ] Onvier直接录像并完整回放
- [ ] 10分钟稳定性

未完成的项目不能标记为成功。

## 2026-07-30启动结果

- 编译：成功，程序1000738 bytes，全局变量56904 bytes
- 烧录：COM3成功，写后哈希校验通过
- 启动：成功
- 传感器：GC2145 PID `0x2145`
- PSRAM：8 MB
- JPEG运行时：0.6.1
- RTSP服务：启动成功
- 客户端连接：监视窗口内未收到，因此暂无线上的帧率数据
