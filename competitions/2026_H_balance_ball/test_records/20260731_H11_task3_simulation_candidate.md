# H11 第三题仿真候选交付记录

日期：2026-07-31

状态：`SIMULATION-PASSED / HOST-BUILT / HARDWARE-UNVERIFIED`

## 保留版本

- 第四/第五题实机认可 STM32：H10T1J，HEX SHA-256
  `22BCD1C94C6ECBB1945DA3E7B8489AF74978FEBA230581E6E665F63069E1909D`；
- K230：H08O，SHA-256
  `AD5204EA87515A912C2DAB84365B4908B576241A48F3839064BA7CF41F60908E`；
- H09 第三题部分实机基线保持不改。

## 新候选

- 工程：`stm32/candidates/STM32-H11_task3_sim_profile_uart4_telemetry/`
- HEX SHA-256：
  `3FFDFE6AF59343A752559FEDE89029BFAB48B199F4DE72C21214965B09BD9584`
- `main.c` SHA-256：
  `83CDC4DDFB94EEC2A03CC1D9726A18C80CF723E053C08DF88F3F9CBD8F63D566`
- Keil ARMCC全量重建：0 errors、0 warnings。

## 仿真摘要

- 对抗集合：108/108；
- 最终常量独立10000组：9688通过；
- 名义：1.60 s切换、4.24 s完成；
- 低增益高摩擦边界：4.94 s完成；
- 快速低阻尼边界：4.02 s完成；
- 10000组全批位置极值：+5.732/-5.957 cm。

仿真是模型证据，不是实机成功。没有执行烧录。

## 首次实机顺序

1. K230运行H08O，确认中心读数、方向和57 FPS正常；
2. 烧录H11后不要立即按K1，先等OLED为`K1:READY`；
3. 球静止放在0 cm，手守K3，开始手机录像和COM7只读记录；
4. 按一次K1；若运动方向不对、越过+6 cm、越过-6 cm、出现电机/视觉故障，
   立即按K3；
5. 记录`RUN:+5 -> CAP:+5 -> RUN:-5 -> CAP:-5 -> DONE:-5`及总时间；
6. 第一次只跑一轮，回传视频和COM7后再决定是否改一个参数。

