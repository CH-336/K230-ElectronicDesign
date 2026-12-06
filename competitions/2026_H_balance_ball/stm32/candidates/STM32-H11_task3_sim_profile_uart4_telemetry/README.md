# STM32-H11 第三题仿真速度曲线候选

状态：`SIMULATION-PASSED / HOST-BUILT / HARDWARE-UNVERIFIED`

H11 从已留档的 H10T1J 独立复制，保留其 `-3.25°` 机械水平、Emm
绝对位置同步、300 ms MOVE 回包等待、UART4 遥测和视觉短失安全语义。
H09、H10T1J、H08O 均未修改。

## 用途

配合 `K230-H08O_bilateral_calibrated_rtsp_offline_uart2.py`，在小车静止时执行：

1. 小球从中心 `0 cm` 到 `+5 cm`；
2. 进入位置/速度窗口后自动换向；
3. 到 `-5 cm` 连续稳定 300 ms 后显示 `DONE:-5`；
4. 总计时目标不超过 5 s。

这是第三题实机候选，不是已通过实机的结论。

## 控制结构

- 外层：剩余距离制动速度曲线
  `v_ref=min(v_max,sqrt(2*a_brake*distance))`；
- 过渡段：速度误差、少量位置误差、方向静摩擦前馈；
- 距目标 `0.56029 cm` 内：切换到 H10 已实机使用过的 `Kp=2.0`、
  `Kd=1.6` 捕获律，最大相对倾角 `6.62450°`；
- 最终完成判定：约 120 ms 长窗速度，位置窗 `0.76613 cm`、速度窗
  `2.24019 cm/s`，连续 300 ms；
- 完成后：在目标周围 `0.55 cm` 内回机械水平，避免再次踢球；漂出后才恢复保持。

完整参数见 `参数记录.md`；模型、搜索脚本和结果位于
`competitions/2026_H_balance_ball/simulation/task3/`。

## 按键与安全

- 只有 OLED 显示 `K1:READY`、球位于中心附近且机构已在水平位时按 K1；
- K2 取消并回水平；K3 立即急停并锁存；
- 视觉短失显示 `VISION:WAIT`，回水平，连续 3 帧有效后恢复；
- `|x| >= 10 cm`、电机故障或连续查询失败会停止任务；
- 第一次实机必须有人守住 K3，不从 `±5 cm` 或边缘启动。

## UART4/COM7 遥测

115200，标签 `H11`：

```text
$T,H11,tick,seq,flags,X,RAW,V60,V120,E,I,U,MOTOR,DROP,STATUS,MSTATUS#
```

位置、速度和角度数值均放大 100。`V60` 用于实时控制，`V120` 只用于最终
稳定判定。电脑端仍只读，不发送电机控制命令。

## 构建产物

- Keil 工程：`MDK-ARM1/Project0.uvprojx`
- HEX：`MDK-ARM1/Project0/Project0.hex`
- 最终全量重建：`0 Error(s), 0 Warning(s)`
- HEX SHA-256：
  `3FFDFE6AF59343A752559FEDE89029BFAB48B199F4DE72C21214965B09BD9584`

