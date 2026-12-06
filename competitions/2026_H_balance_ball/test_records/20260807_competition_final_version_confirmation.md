# 比赛现场最终视觉与滚球版本确认

日期：2026-08-07

状态：`USER-REPORTED COMPETITION-FINAL VERSION ASSOCIATION / NO DEVICE READBACK`

## 用户确认

用户赛后明确说明：

- 比赛现场 K230 使用 `K230-H08O`；
- 比赛现场滚球 STM32 使用 `STM32-H20`。

用户同一消息没有给出循迹/车轮工程的具体编号，因此该版本继续标为待补录。H20
包含 JY61 代码支路，但本次确认没有说明现场是否实际接线并启用 JY61。

## 当前仓库参考文件

### K230-H08O

文件：
`k230/candidates/K230-H08O_bilateral_calibrated_rtsp_offline_uart2.py`

SHA-256：
`AD5204EA87515A912C2DAB84365B4908B576241A48F3839064BA7CF41F60908E`

### STM32-H20

目录：
`stm32/candidates/STM32-H20_jy61_task456_level_trim_target10/`

`Core/Src/main.c` SHA-256：
`11B3643538704960013659E6462953848564411C9B9D9D138A60BBD00D75904C`

`MDK-ARM1/Project0/Project0.hex` SHA-256：
`B33218EF0D4F3BB3C1742533545EB0C3A8CB08B55DC92FF09F7F97B946FE13B8`

## 证据边界

- 上述版本关联来自用户赛后明确确认；
- 哈希标识当前仓库文件，不是从比赛现场设备读回；
- 没有现场最终 HEX/K230 `main.py` 镜像、正式计时、最大误差、最终水平偏置或
  裁判评分表可做独立核验；
- H22 是更晚创建的候选，但用户确认现场使用 H20，因此不能把 H22 标成现场最终版；
- 该记录不改变 H11 + H08O 的第三题“用户反馈效果很好但量化原始证据不完整”边界。
