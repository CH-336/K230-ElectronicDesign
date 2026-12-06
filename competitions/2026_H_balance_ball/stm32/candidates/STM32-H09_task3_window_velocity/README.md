# STM32-H09 新机构窗口测速 PD 候选

状态：`CANDIDATE / HARDWARE-PARTIAL`

本候选从 `STM32-H08_task3_physics_profile` 独立复制，未覆盖 H08。

## 建立依据

新球杆传动件参数：

- 电机轴心到曲柄连接孔：35 mm；
- 中间连杆两轴心：55.5 mm；
- 顶部最大升降行程：57.1 mm。

旧机构曲柄半径为 23 mm，新机构半径为 35 mm，几何作用约增强
`35 / 23 = 1.52` 倍。H08 录像还证明了执行方向已经反转：

```text
目标先去 +5 cm
实际轨迹 0 -> -1.33 -> -3.54 -> -6.38 -> -9.13 -> -11.06 cm
```

到 `-11.06 cm` 后触发 H08 的边缘停机，随后球回到约 `-3.96 cm`
不是闭环完成。

## H09 控制方法

H09 不再使用旧机构的物理加速度换算，也不再对速度做第二次微分。

1. 每个新 K230 位置帧都保存位置和实际接收时间戳。
2. 在历史帧中寻找距当前 45～85 ms、最接近 60 ms 的位置。
3. 计算窗口速度并低通：

```text
Vraw = (Xnow - Xold) / dt
V = V + alpha * (Vraw - V)
```

4. 直接生成电机角度：

```text
E = Target - X
U = Sign * (Kp * E - Kd * V)
```

当前根据新机构录像把 `Sign` 改为 `+1`。

## 首轮参数

```c
BALL_KP_MOTOR_DEG_PER_CM        2.00
BALL_KD_MOTOR_DEG_PER_CMPS      1.60
BALL_MOTOR_FROM_CONTROL_SIGN    1.0
BALL_SPEED_WINDOW_TARGET_MS     60
BALL_SPEED_FILTER_ALPHA         0.40
BALL_MOTOR_LIMIT_DEG            14.0
BALL_MOTOR_SLEW_DEG_PER_SECOND  160.0
BALL_STATIC_MIN_MOTOR_DEG       4.0
```

OLED 含义：

```text
X：滤波位置       T：当前目标
V：窗口速度       E：位置误差
PD:+5 / PD:-5    电机通信状态
W：测速窗口ms     U：发送前电机目标角
```

## 第一次实机

1. 水管水平上电，球放到中心并静止。
2. OLED 显示 `K1:READY` 后按 K1。
3. 首先只确认前 0.5 秒：球必须向右侧正方向运动。
4. 若仍向左，按 K1取消或K3停止，不继续跑完整行程。
5. 方向正确后再记录完整 `0 -> +5 -> -5`，画面同时拍到水管和 OLED。

H09 已完成首轮实机部分验证：方向正确，球从中心快速运行到约 `+3.7 cm`
后进入慢速精调，在约 `+4.8 cm` 满足切换条件并反向；反向运行到约
`-4 cm` 后进入慢速精调。尚未取得总耗时、最终稳定位置和
`DONE:-5` 证据，因此不能标记为第三问完成。

## 工程

- Keil：`MDK-ARM1/Project0.uvprojx`
- HEX：`MDK-ARM1/Project0/Project0.hex`
- 构建日志：`MDK-ARM1/STM32-H09_build.log`
- 回退：`../STM32-H08_task3_physics_profile/`
