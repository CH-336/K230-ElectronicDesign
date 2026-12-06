# ESP32-H04 GC2145 RTSP/MJPEG候选

状态：`BOOT-TESTED / 尚未实机播放验证`

H04保留H01-H03，专门验证RTSP/RTP是否能绕过H03在浏览器HTTP分块发送层
停在第一帧的问题。本候选只做图传，不做识别或控制。

## 数据路径

```text
GC2145 480x320 YUV422
  -> esp_new_jpeg 0.6.1 软件编码，JPEG 4:2:0质量60
  -> RFC 2435 RTP/JPEG，payload type 26
  -> RTSP 554端口，RTP/UDP优先
  -> Onvier或VLC
```

地址：

```text
热点：ESP32-H-VIDEO
密码：CHANGE_ME_PASSWORD
RTSP：rtsp://192.168.5.1/a
```

ESP32-S3没有H.264/H.265硬件编码，因此此RTSP流仍是MJPEG。RTSP可以改善接收端
兼容性和缓冲策略，但不能消除约65至70 ms的软件JPEG编码耗时，也不能据此宣称
1K 60 fps。

RTSP服务器基于MIT许可的`rjsachse/ESP32-RTSPServer` 1.3.5，并在本地修正为：

- RTP/JPEG只发送熵编码扫描段，不把完整JFIF文件直接塞进RTP负载；
- 4:2:0使用RFC 2435 Type 1；
- AP模式SDP使用`WiFi.softAPIP()`。

首轮只允许一个客户端。播放器应优先使用RTP/UDP；若UDP不可用，再测试TCP。

## 当前证据

- Arduino 3.3.11编译成功；
- 固件写入COM3并通过写后哈希校验；
- 实机识别ESP32-S3 rev 0.2、8 MB Flash、8 MB PSRAM和GC2145；
- `esp_new_jpeg`运行时版本确认为0.6.1；
- RTSP服务成功监听并打印`rtsp://192.168.5.1/a`；
- 尚未收到客户端RTSP连接，因此画面、帧率和延迟不能标记为成功。

应用固件SHA256：

```text
38F633E7391441496D50A051D55151163F330756D521CFA33188D81C058C16DC
```
