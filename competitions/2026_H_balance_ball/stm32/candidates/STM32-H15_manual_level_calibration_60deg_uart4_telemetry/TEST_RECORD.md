# STM32-H15 测试记录

状态：`HOST-BUILT / 0 ERRORS / 0 WARNINGS / NOT FLASHED / NOT HARDWARE-TESTED`。

- 2026-08-01：仅将手动校准命令范围改为 `±60 deg`，反馈故障边界改为 `±62 deg`；Keil ARMCC 构建通过（`0 errors / 0 warnings`）。未烧录、未进行硬件动作测试。

2026-08-01：从 H13 独立复制，移除运行中的球保持调用，建立“读取当前位置并同步、无按键不运动、K1/K2 单步 0.25°、K1 长按标记、K3 急停”的校准状态机。UART4 校准遥测使用短时阻塞发送。

Keil ARMCC 全量构建：`0 Error(s), 0 Warning(s)`。没有由 Codex 烧录，也没有发送任何电机或寄存器写命令。

待用户实机验证：首次同步不运动、K1/K2 方向、单步幅度、A/C 符号、K3 急停、COM7 连续性和最终水平命令。
