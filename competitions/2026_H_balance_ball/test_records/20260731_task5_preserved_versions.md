# 第五项实机版本留档

日期：2026-07-31

状态：`USER-CONFIRMED VERSION PAIR / REAL-HARDWARE VIDEO / JUDGE RESULT NOT RECORDED`

用户在提供第五项实机录像和官方题目 PDF 后，确认最后调试的 STM32 与 K230
版本表现较好，要求保留。录像本身没有显示候选标签，本记录的版本归属依据是
用户在对话中的明确确认，不把它扩展为裁判通过结论。

## STM32

- 候选：`STM32-H10T1J_center_hold_left_stiction6p0_uart4_telemetry`
- HEX：`MDK-ARM1/Project0/Project0.hex`
- HEX SHA-256：
  `22BCD1C94C6ECBB1945DA3E7B8489AF74978FEBA230581E6E665F63069E1909D`
- `Core/Src/main.c` SHA-256：
  `53454F8D9994C8916975E68A52394C95889A2AA365745E5335E11BCA07FF4071`
- 该目录以后作为第五项实机版本只读保留；第三项调整必须另建候选。

## K230

- 候选：`K230-H08O_bilateral_calibrated_rtsp_offline_uart2.py`
- 标签：`H08O-I1`
- 源码 SHA-256：
  `AD5204EA87515A912C2DAB84365B4908B576241A48F3839064BA7CF41F60908E`
- 包含 H08M 左右标定、UART2、关闭 IDE 镜像、3 s 脱机等待，以及独立
  960×540 H.264 RTSP 通道。
- 该文件以后作为第五项实机版本只读保留；第三项仿真不修改视觉映射。

## 视频和题目边界

- 视频：`4029b6da0f17e2060c291607974e2088.mp4`，约 33.46 s，960×540。
- 官方第五项：A 点启动，球从 O 点开始，顺时针一圈通过 A，总时间不超过
  30 s，行驶过程中相对 O 的误差绝对值不超过 1 cm。
- 当前未保存 OLED 正式计时起止、0.1 cm 刻度最大误差或裁判判定，故只能
  称为“表现较好的第五项实机版本”，不能记录为第五项正式通过。
