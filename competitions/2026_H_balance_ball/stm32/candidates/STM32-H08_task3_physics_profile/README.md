# STM32-H08 实时速度/加速度物理轨迹候选

状态：`HOST-BUILT / HARDWARE-UNVERIFIED`

本候选复制自 `STM32-H07_task3_left_brake`，没有覆盖 H01-H07。

## 为什么改

H07实机运行时，小球在左侧约 `-4 cm` 提前停住。H07制动区取消了最低驱动力，
而剩余约1 cm位置误差产生的命令不足以克服静摩擦，所以无法继续到 `-5 cm`。

H08不再按固定位置分段套用PD参数，而是让VET6使用每个K230位置帧及其实际接收
时间戳实时计算：

- 位置 `X`，cm；
- 速度 `V`，cm/s；
- 加速度 `G`，cm/s²；
- 根据剩余距离计算的允许速度 `R`，cm/s；
- 由物理模型换算出的电机角命令 `U`，deg。

## 控制公式

### 1. 速度和加速度

VET6只在K230帧序号变化时更新估计，帧间隔采用实际接收时间：

```text
原始速度 = (本帧位置 - 上帧位置) / 实际帧间隔
原始加速度 = (本次滤波速度 - 上次滤波速度) / 实际帧间隔
```

位置、速度、加速度分别低通，避免0.01 cm量化和检测框微抖被微分放大。

### 2. 剩余距离速度轨迹

```text
R = 方向 × min(最大速度, sqrt(2 × 设定制动加速度 × 有效剩余距离))
```

离目标远时允许较高速度；越靠近目标，允许速度按平方根连续下降，而不是到某个
点突然切换。球若在 `-4 cm` 静止而目标为 `-5 cm`，`R`仍指向左侧，因此会继续
推进。

### 3. 期望加速度

```text
期望加速度 =
    速度增益 × (允许速度R - 实际速度V)
    - 加速度反馈时间 × 实际加速度G
```

### 4. 滚球与机构换算

把钢球近似为无滑动滚动的实心球：

```text
球加速度 = (5/7) × g × sin(摆杆角)
```

在小角度下：

```text
摆杆角 / 电机角 ≈ 曲柄半径 / 作用臂 = 2.3 / 23.6
```

因此当前模型约为：

```text
1°电机角 ≈ 0.097°摆杆角 ≈ 1.19 cm/s²球加速度
```

实际PVC管摩擦、连杆间隙和安装误差会使该值偏离理论值，所以保留
`BALL_MODEL_GAIN`供实机标定。

## OLED

```text
X：滤波位置       T：当前目标
V：实际速度       R：允许速度
PHY:+5/PHY:-5     电机通信状态
G：实际加速度     U：电机目标角
```

进入最终保持后显示 `DONE:-5`；超过5 s显示 `LATE:*`但继续运行。

## 首轮参数

都在 `Core/Src/main.c` 顶部：

```c
BALL_MODEL_GAIN                       1.00
BALL_PROFILE_MAX_SPEED_CMPS          10.0
BALL_PROFILE_BRAKE_ACCEL_CMPS2       18.0
BALL_PROFILE_STOP_MARGIN_CM           0.35
BALL_VELOCITY_GAIN_PER_SECOND         1.80
BALL_ACCEL_FEEDBACK_SECONDS           0.08
BALL_COMMAND_ACCEL_LIMIT_CMPS2       18.0
BALL_MOTOR_SLEW_DEG_PER_SECOND      140.0
BALL_STATIC_MIN_MOTOR_DEG             6.0
```

## 怎么调

首次先不改参数，录一整段同时看水管和OLED。

- 仍然冲过目标：先把`BALL_PROFILE_MAX_SPEED_CMPS`从10降到8。
- 接近目标时仍太快：把`BALL_PROFILE_BRAKE_ACCEL_CMPS2`从18降到14。
  在本公式中该值越小，同一剩余距离对应的允许速度越低，也就是越早减速。
- 又停在`-4 cm`附近：把`BALL_STATIC_MIN_MOTOR_DEG`从6加到8，或把
  `BALL_PROFILE_STOP_MARGIN_CM`从0.35降到0.20。
- 整体反应太慢：把`BALL_VELOCITY_GAIN_PER_SECOND`从1.8加到2.2。
- OLED的`G`抖得很大并导致`U`乱跳：把
  `BALL_ACCEL_FEEDBACK_SECONDS`从0.08降到0.04；不要先改位置参数。
- 同样的期望加速度下实际球加速比理论更快：把`BALL_MODEL_GAIN`从1.0增大；
  实际更慢则减小。一次只改10%。

## 首次实机需要记录

至少录到下列数据：

- 中心出发时 `V/R/G/U`；
- 接近右侧 `+5 cm` 时的最大速度和最远位置；
- 折返穿过中心时的 `V/R/G/U`；
- 接近左侧 `-5 cm` 时的最大速度、最远位置；
- 是否出现 `DONE:-5`，以及是否在5 s内。

## 工程与固件

- Keil工程：`MDK-ARM1/Project0.uvprojx`
- HEX：`MDK-ARM1/Project0/Project0.hex`
- 构建日志：`MDK-ARM1/STM32-H08_build.log`
- 回退版本：`../STM32-H07_task3_left_brake/`
