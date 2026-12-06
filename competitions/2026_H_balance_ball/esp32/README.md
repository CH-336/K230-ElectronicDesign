# ESP32 备选图传方案（未选用）

> **最终结论：ESP32-S3 图传方案实测效果不好，最终没有采用。**
> 仓库所有者于 2026-12-06 确认。
>
> 2026 H 题比赛的图传主线始终是 **K230 + H.264 RTSP**
> （`rtsp://192.168.169.1/a`，见 `competitions/2026_H_balance_ball/`）。
> 本目录内容仅作技术探索留档，**不代表最终方案，也不要作为复现起点**。

## 为什么没采用

ESP32-S3 没有 H.264/H.265 硬件编码，GC2145 也没有原生 JPEG 输出，
只能软件编码，代价很高：

| 指标 | 实测 |
| --- | --- |
| 软件 JPEG 单帧耗时 | 64.8–68.0 ms |
| 320×240 实际帧率 | 7.1–8.3 fps |
| 码率 | 0.22–0.26 Mbit/s |

画面明显卡顿且清晰度不足；提高分辨率只会让帧率进一步下降，
因此这条路无法达到"1K 60 fps"级别的图传要求。

对比之下 K230 主线的 H.264 硬件编码可稳定输出 960×540 @ 25 fps。

## 目录内容

| 目录 | 说明 |
| --- | --- |
| `ESP32-H01_mjpeg_ap_only/` | HTTP MJPEG + AP 热点。实机跑通，帧率不足 |
| `ESP32-H02_gc2145_yuv_fast_mjpeg/` | GC2145 YUV 高速 MJPEG 候选 |
| `ESP32-H03_gc2145_new_jpeg/` | esp_new_jpeg 0.6.1 软件编码候选 |
| `ESP32-H04_gc2145_rtsp_mjpeg/` | RTSP + RFC 2435 RTP/JPEG 候选（仍是 MJPEG，不是 H.264） |
| `third_party/` | 第三方库源码副本：`ESP32_RTSPServer_1_3_5`、`ESP_New_JPEG_0_6_1` |

各候选目录下有各自的 `README.md` 与 `TEST_RECORD.md`，记录当次实机结果。

## 注意

- **`artifacts/esp32/ESP32-H01_mjpeg_ap_only/factory_backup/` 里是原厂 8 MB
  全片固件备份，是唯一的恢复源，不要删。**
- 各候选的 `build/` 编译缓存和 `artifacts/esp32/deps/` 第三方库工作副本
  已于 2026-12-06 清理；需要时用 arduino-cli 重新编译，库取 `third_party/`。
- 这些候选**不是**比赛证据，也没有参与现场评分。

## 证据边界

以上帧率与耗时数据来自 `TEST_RECORD.md` 中的实机记录，
属于**局部硬件测试**，不是正式性能测量。本方案已停止开发。
