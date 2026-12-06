# STM32-H17 测试记录

状态：`NOT FLASHED / NOT HARDWARE-TESTED`

## 2026-08-01 Keil 构建

使用 ARMCC 5.06 update 5 构建 `MDK-ARM1/Project0.uvprojx`：`0 errors / 0 warnings`。该结果只证明能够编译链接，不是硬件运行证据。

## 2026-08-01 主机仿真

- 独立随机验证 2,000 组：H16 纯视觉 `1491/2000`，H17 参数 `1871/2000`。
- 最大误差均值：`0.655652 cm -> 0.329586 cm`。
- 最大误差 P99：`1.9140 cm -> 1.6031 cm`。
- 最坏样本：`2.5667 cm -> 2.3140 cm`。
- 更强扰动 1,000 组：`612/1000 -> 886/1000`；最大误差均值 `0.8633 cm -> 0.4595 cm`。
- 结论：在当前模型中有明显收益，但仍存在失败样本，不能替代分级实车测试。

结果文件：

- `simulation/task6_jy61/results/jy61_feedforward_comparison.json`
- `simulation/task6_jy61/results/jy61_feedforward_high_range.json`

## 首次硬件验证顺序

1. 不放球、轮子断开或架空，小车静止上电至少 1 s。
2. 只观察 UART4：确认 `IMU_FLAGS` 的 bit0、bit1、bit2 依次有效，`IMU_AGE_MS < 100`。
3. 手推车体沿球杆轴向正、负加速，记录 `IMU_RAW/FILTERED/FF`；先确认轴和符号，不让步进电机带球动作。
4. 若轴错误，修改 `JY61_ACCEL_AXIS`；若符号错误，修改 `JY61_ACCEL_TO_BALL_SIGN`。一次只改一项。
5. 再做轮子架空、杆低角度动作；确认 K3、视觉失联、拔掉 JY61 时补偿归零且无持续运动。
6. 最后才放球，按静止、低速直线、单次加速/制动、弯道、整圈顺序逐级测试。

尚未执行：烧录、串口实物帧确认、步进动作、放球、寻迹或整圈测试。
