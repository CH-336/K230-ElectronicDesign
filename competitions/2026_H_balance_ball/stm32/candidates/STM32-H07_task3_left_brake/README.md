# STM32-H07 左侧分段减速候选

状态：`PARTIAL HARDWARE TEST / NOT ACCEPTED`

本候选复制自 `STM32-H06_task3_geometry_gain`，没有覆盖 H01-H06。

## 实机现象与修改目标

用户对 H06 的初步实机观察为：

- 右侧 `+5 cm` 停点相对准确；
- 随后向左侧 `-5 cm` 运动时，小球穿过中心后的速度过高并从左端飞出；
- 因此 H07 保留右侧 `+5 cm` 的 H06 参数，只修改目标为 `-5 cm` 且小球进入左半边后的控制。

H07 不改变题目状态机，仍然执行：

```text
中心 -> 右侧 +5 cm -> 左侧 -5 cm -> 保持 -5 cm
```

## OLED阶段提示

- `GO:+5`：去右侧 `+5 cm`，参数与 H06 相同；
- `GO:-5`：从右侧返回、尚未穿过中心，参数与 H06 相同；
- `SLOW:-5`：已经穿过中心进入左半边，减小继续加速的倾角并增大速度反馈；
- `BRK:-5`：到约 `-2.0 cm` 后进入提前制动区；
- `DONE:-5`：在 `-5 cm` 位置和速度窗口内稳定 300 ms；
- `LATE:*`：总时间超过 5 s，但为便于调试仍继续控制。

## 可手调参数

参数都集中在 `Core/Src/main.c` 顶部。

### 右侧 +5 cm（先不要改）

```c
BALL_PLUS_KP_MOTOR_DEG_PER_CM       3.00
BALL_PLUS_KD_MOTOR_DEG_PER_CMPS     1.20
BALL_PLUS_LIMIT_DEG                22.00
BALL_PLUS_DRIVE_SLEW_DEGPS         90.00
BALL_PLUS_MIN_ACTIVE_DEG            8.00
```

### 穿过中心后的左侧慢行段

```c
BALL_LEFT_ENTRY_CM                  0.00
BALL_LEFT_KP_MOTOR_DEG_PER_CM       1.80
BALL_LEFT_KD_MOTOR_DEG_PER_CMPS     2.80
BALL_LEFT_LIMIT_DEG                12.00
BALL_LEFT_DRIVE_SLEW_DEGPS         50.00
BALL_LEFT_BRAKE_SLEW_DEGPS        140.00
BALL_LEFT_MIN_ACTIVE_DEG            4.00
```

### 左侧提前制动段

```c
BALL_LEFT_BRAKE_START_CM           -2.00
BALL_LEFT_BRAKE_KP_MOTOR_DEG_PER_CM 1.30
BALL_LEFT_BRAKE_KD_MOTOR_DEG_PER_CMPS 4.00
BALL_LEFT_BRAKE_LIMIT_DEG          10.00
BALL_LEFT_BRAKE_DRIVE_SLEW_DEGPS   40.00
BALL_LEFT_BRAKE_RETURN_SLEW_DEGPS 160.00
BALL_LEFT_BRAKE_MIN_ACTIVE_DEG      0.00
```

`DRIVE_SLEW`限制继续增加倾角的速度；`BRAKE/RETURN_SLEW`限制回平或反向制动的速度。
两者分开是因为把所有变化都放慢会同时拖慢刹车，反而更容易冲出。

## 首次测试

1. 水管水平上电，小球静止放在中心，等 OLED 显示 `K1:READY`。
2. 手放在 K3，松开 K1。
3. 确认右侧阶段仍显示 `GO:+5`，到达后自动切换 `GO:-5`。
4. 小球穿过中心时应显示 `SLOW:-5`，约到 `-2.0 cm` 时显示 `BRK:-5`。
5. 录到 OLED 的 `X/V/U/A/S` 和整根水管，尤其保留穿过 0、-2、-5 cm 的过程。

实机结果：没有再直接飞出，但在左侧约`-4 cm`提前停住，未进入H07要求的
`-5±0.6 cm`完成窗口，因此H07未通过。后续物理速度轨迹候选见
`../STM32-H08_task3_physics_profile/`。

## 调参方向

- 左侧仍冲出：把 `BALL_LEFT_BRAKE_START_CM` 从 `-2.00` 改为 `-1.00` 或 `0.00`，数值越靠近 0，制动越早。
- 左侧速度整体仍太快：把 `BALL_LEFT_LIMIT_DEG` 从 `12` 降到 `10`，或把 `BALL_LEFT_DRIVE_SLEW_DEGPS` 从 `50` 降到 `40`。
- 已反向刹车但仍刹不住：把 `BALL_LEFT_BRAKE_KD...` 从 `4.0` 加到 `4.5`，或把 `BALL_LEFT_BRAKE_RETURN_SLEW...` 从 `160` 加到 `180`。
- 在 `-5 cm` 前很远就停住：把制动点从 `-2.00` 改为 `-2.50`，或把制动 `Kd` 从 `4.0` 降到 `3.5`。
- 到 `-5 cm` 附近来回摆：先把制动 `Kp` 从 `1.3` 降到 `1.1`，不要先加积分。

每次只改一个参数，并保存一段完整视频。

## 工程与固件

- Keil工程：`MDK-ARM1/Project0.uvprojx`
- HEX：`MDK-ARM1/Project0/Project0.hex`
- 构建日志：`MDK-ARM1/STM32-H07_build.log`
- 回退版本：`../STM32-H06_task3_geometry_gain/`
