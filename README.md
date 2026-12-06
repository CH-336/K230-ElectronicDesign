# K230 电赛备赛与 2026 H 题平衡球小车

从 [H 题赛后复盘](competitions/2026_H_balance_ball/docs/赛后总复盘_20260807.md) 开始，再读[问题与解决方案手册](competitions/2026_H_balance_ball/docs/问题与解决方案手册_20260807.md)。成员赛后确认现场视觉是 **K230-H08O**，摆杆滚球电控是 **STM32-H20**。循迹固件版本待补录。省级一等奖为成员自述；仿真与编译结果不是实测成绩。

- [视觉候选代码](competitions/2026_H_balance_ball/k230/candidates)；[模型与 SD 卡部署](competitions/2026_H_balance_ball/k230/models/K230-H-YOLO11-04_roi_320x96_20260731/README.md)。
- [比赛用 STM32-H20 工程](competitions/2026_H_balance_ball/stm32/candidates/STM32-H20_jy61_task456_level_trim_target10)；视觉串口为 115200 8N1，位置左负右正。先断开执行器核对协议和符号，再按候选记录上机。
- [训练与复盘](artifacts/h_ball_pilot_training_20260730)、[仿真](competitions/2026_H_balance_ball/simulation)、[测试记录](competitions/2026_H_balance_ball/test_records)、[四次集训汇报技术页](presentations)、[报告文字版](reports)、[通用视觉示例](shared/vision_toolbox_candidates)。

本版以平衡球、运动控制、通用视觉与备赛经验为主。原始 Office、聊天、含身份线索的照片视频、外部商品图和瞄准发射系统实现不随包提供。部分历史记录会提及未随包的附件或早期称呼，以本页和模型说明为准。

团队原创代码采用 [MIT](LICENSE)。供应商代码及库沿用各目录许可及署名；YOLO11 模型和相应衍生部分采用 [AGPL-3.0](https://www.gnu.org/licenses/agpl-3.0.html)，参见 [Ultralytics 许可](https://www.ultralytics.com/license)。MIT 不替第三方内容重新授权。
