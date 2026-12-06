# STM32-H10T1I 测试记录

## 2026-07-31 建立

- 基线固件：H10T1H。
- K230 脚本：K230-H08L-I1。
- 唯一变化：左侧静摩擦最低相对倾角 `5.00° -> 5.50°`。
- Keil 全量构建：0 errors，0 warnings。
- HEX SHA-256：
  `85CD8B44B950CA609037D8861A9085AF779523D43FF6485BFF6314DD39393DE3`。
- ST-LINK：Erase Done，Programming Done，Verify OK，Application running。
- 实机从约 `-1.05 cm` 启动，仅移动到 `-0.63 cm` 后静止。
- `I=+2.50°` 饱和，绝对命令 `U=+2.25°`，即相对水平 `+5.50°`；
  电机反馈约 `-2.19°`，`HOLD:0 / POS:OK`，遥测无丢帧。
- 结论：5.50° 仍低于当前结构左侧局部启动阈值。

原始记录：
`test_records/20260731_H10T1I_after_user_K1_check_COM7.txt`。
