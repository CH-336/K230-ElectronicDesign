# STM32-H22：短暂丢视觉时保持最后电机目标的候选

状态：`HOST-BUILT (0 ERRORS, 0 WARNINGS) / NOT FLASHED BY CODEX / NOT HARDWARE-VERIFIED`

H22 从 H21 独立复制。H21 的 ±10 cm、25 ms 参数、K3 水平微调、JY61 和所有 UART/电机/行程保护均保留。

唯一策略改变：保持已启动后，若视觉数据过期、无效、滤波未就绪或连续有效帧少于 3，H22 显示 `VISION:HOLD`，冻结电机最后**已接受**的绝对位置目标，并禁止发送新的 `0xFD` 位置命令。连续 3 帧视觉恢复后，才恢复 H21 闭环计算和发送。

这避免 H20/H21 的 `VISION:WAIT` 在转弯短暂丢框时把摆杆迅速拉回水平、使已有速度的钢球过冲。它不是盲目预测，也不在无视觉时下发新的追球命令。

UART4 标签为 `H22JY9600`。`VISION:HOLD` 持续较久说明应优先排查 K230 识别或 UART5，不应依赖该状态完成行车。

建议实测顺序：轮子架空，先人为遮挡球约 50–150 ms，确认电机目标不跳回水平；再短时间转向；最后才做完整第五/六题行车。工程入口：[MDK-ARM1/Project0.uvprojx](MDK-ARM1/Project0.uvprojx)。
