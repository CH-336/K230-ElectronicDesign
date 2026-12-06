# STM32-H15 手动水平位置校准工具

状态：`HOST-BUILT / 0 ERRORS / 0 WARNINGS / NOT FLASHED / NOT HARDWARE-TESTED`。

H15 从 H14 独立复制，只用于寻找摆杆水平命令，不包含第五/第六题球保持。H14、H13、H11、H10T1J、H08O 及历史候选均未修改。

## 安全语义

- 上电后先用 Emm `0x36` 查询实际角度，把命令同步为当前位置，再使能电机。
- 建立链路和使能不会发送位置移动命令；只有短按 K1/K2 才能改变命令角。
- 单次步长 `0.25 deg`，速度 `10 RPM`，命令范围 `-60 ... +60 deg`；反馈绝对值超过 `62 deg` 锁存故障。H15 只放宽这两个范围，未取消故障锁存或 K3 急停。
- K3 为立即锁存急停，恢复必须复位 STM32。
- UART4 改为 100 ms 一次的阻塞式短帧输出，避免校准工具被中断发送状态卡住。

## OLED

```text
A:+xx.xx  C:-xx.xx
D:+xx.xx  S:0.25
CAL:READY READY
K1+ K2- HOLD=MK
```

- `A`：Emm 实际反馈角；它与绝对命令符号相反。
- `C`：当前绝对命令角，之后应填写回保持固件的水平常量。
- `D`：相对本次启动位置移动了多少命令角。
- `S`：每次短按步长。

## 操作

1. 烧录 H15 前取下钢球或放到中部，手离开连杆，手守 K3。
2. 保持机构在你选定的最低基准位，给 Emm 上电并复位 STM32。
3. 等 OLED 同时出现 `CAL:READY` 和 `READY`/`POS:OK`。在此之前按 K1/K2不会运动。
4. 短按一次 K1：命令 `C + 0.25 deg`；短按一次 K2：命令 `C - 0.25 deg`。第一次只按一下确认实际方向。
5. 每次移动后等待机械稳定，再观察水平尺或把球放到中部看静态漂移；不要连续快速按键。
6. 找到水平后长按 K1 约 0.8 s，显示 `LEVEL:MARK`。长按只在 RAM 中标记当前 `C`，不移动、不写 Flash。
7. 记录 OLED 的 `C` 和 `D`；以 `C` 作为后续 H13 派生保持固件的 `BALL_LEVEL_COMMAND_DEG` 候选。

若显示 `WAIT:LINK/POS:TO`，检查 Emm 地址 1、115200、固定校验 `0x6B`、PB10/PB11 和共地；若显示 `CAL:RANGE` 或 `MTR:ANG`，H15 不允许继续移动，应断开电机电源后重新放置机构。

## UART4/COM7

115200、8N1、PC10 TX，格式：

```text
$T,H15CAL,tick,flags,CMD,ACT,START,MARK,DROP,CAL_STATUS,MOTOR_STATUS#
```

角度字段均为百分之一度。`flags`：bit0 链路、bit1 使能、bit2 命令已同步、bit3 已标记水平、bit5 急停/故障、bit7 电机 UART 错误。

工程：`MDK-ARM1/Project0.uvprojx`

HEX：`MDK-ARM1/Project0/Project0.hex`
