# ESP32-H03 GC2145 + esp_new_jpeg候选

状态：`CANDIDATE / 已编译、烧录和启动，等待客户端图传测试`

H03保留H01与H02，专门验证乐鑫新版`esp_new_jpeg`是否能把GC2145的
YUV422软件编码瓶颈降到可用范围。本候选仍然只做图传。

## 配置

- ESP32 Arduino core 3.3.11；
- 官方`esp_new_jpeg` 0.5.0预编译组件；
- 480x320 GC2145 YUV422；
- 20 MHz XCLK；
- PSRAM双缓冲、`CAMERA_GRAB_LATEST`；
- JPEG 4:2:0，质量60；
- 使用同步单任务编码，避免辅助任务与Arduino HTTP任务互相等待；
- 单个HTTP MJPEG客户端、无缓存、`TCP_NODELAY`。

## 地址

```text
热点：ESP32-H-VIDEO
密码：CHANGE_ME_PASSWORD
网页：http://192.168.5.1/
图传：http://192.168.5.1:81/stream
```

串口统计是实际发送成功的帧率，不使用厂家源码固定填写的
`X-Framerate: 60`作为性能证据。

## 当前证据

- Arduino 3.3.11 / ESP-IDF 5.5.5编译成功；
- 官方`esp_new_jpeg` 0.5.0预编译库成功链接；
- 合并固件为8 MB DIO镜像，结构和Validation Hash有效；
- 已成功写入COM3，写入后哈希校验通过；
- 实机启动识别GC2145、8 MB PSRAM、480x320 YUV422双缓冲；
- 热点和HTTP服务器已启动；
- 尚未有客户端连接，因此真实性能和画面正确性仍未验证。

固件SHA256：

```text
50658AD89846FF0D0EB2D49FC2AF1BB3F79C15D2502E9408D61CB1CEDA0BF5B3
```
