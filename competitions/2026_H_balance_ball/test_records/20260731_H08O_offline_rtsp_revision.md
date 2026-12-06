# K230-H08O 脱机图传修订记录

日期：2026-07-31

状态：`USER-CONFIRMED IN TASK-5 VERSION PAIR / EXACT STARTUP LOG NOT ARCHIVED`

## 相对 H08N-I1 的变化

- 新候选文件，不覆盖 H08N。
- 标签：`H08O-I1`。
- `IDE_MIRROR_ENABLED=False`。
- 在网络、摄像头、屏幕和编码器初始化之前增加可中断的
  `BOOT_START_DELAY_MS=3000`。
- 其余 H08M 左右标定、YOLO、UART2、960×540/25 FPS/1600 kbit/s RTSP
  和安全帧均不变。

## 主机检查

- Python `compile()`：通过。
- 与 H08M 对比，7 个标定/UART测量函数 AST 完全一致。
- 尚未证明脱机屏幕、AP、RTSP、识别帧率和 UART 在真实 K230 上可用。

## 实机步骤

1. 将 H08O 内容保存为 K230 SD 卡根目录 `/sdcard/main.py`。
2. K1 不按，完全断电后重新上电。
3. 前 3 秒屏幕保持未初始化属于预期；等待约 5–10 秒观察屏幕。
4. 确认标签 `H08O-I1`，再连接 AP `CHANGE_ME_SSID`。
5. 打开 `rtsp://192.168.169.1/a`，比较清晰度和流畅度。
6. 若仍黑屏，用 USB 连接 CanMV IDE 运行同一文件并保留完整 traceback，
   不继续盲改延时。
