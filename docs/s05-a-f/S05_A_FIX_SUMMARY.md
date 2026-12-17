# S05-A-F 实施与复验摘要

本文记录移除选择器之前的 S05-A-F 历史双控制器构建。自提交 `7aabbc3` 起，该升级分支只构建 NEXT。

NEXT 已接入 Iq 承重代理、受控起立与卸载、双对角交接、状态反馈步态调参、按 App 接受拍号维护支撑力历史和分层遥测。LEGACY 仍为默认。其 ARM Flash 加载镜像及 schema 与起点逐字节一致。

宿主 5/5，DWT、Wheel、SHS、UART 和遥测 17/17 通过。242 帧 QP 在按工况热启预算 160 次时接受全部 240 个可行样本，另外两个输入按类别拒绝。逐帧冷启 160 次保留两个拒绝。完整看门、失联、准备反事实、折叠首拍、悬空拒绝、晚 Load 和原对角失撑结果见分阶段报告与 CSV。

## 复核入口

| 项目 | 路径 |
| --- | --- |
| 基线、来源 | S05_A_F00_Baseline.md |
| 承重、受控起立 | S05_A_F01_Startup_and_Estimation.md |
| 双对角、连续加载、起摆与摆动 | S05_A_F02_Gait_Transition.md |
| 状态反馈步态 | S05_A_F03_Adaptive_Gait.md |
| 接口、遥控、工程语义 | S05_A_F04_Engineering_Fixes.md |
| 构建、回归、资源 | S05_A_F05_Regression.md |
| 按编号追踪 | AUDIT_ISSUE_RESOLUTION.csv、REQUIREMENT_TRACEABILITY.csv |

ZIP 包包含冻结起点的差异、文件清单、入口脚本、原夹具与日志、适应曲线、起立及换相记录、原 QP 语料重放、ARM ELF/MAP 与 hash。对照起点源码优先审阅 ctrl_core.c、ctrl_estimate.c、ctrl_gait.c、ctrl_support.c、ctrl_adapt.c、app_legs_next.c 与 app_motorSHS.c。

## 尚待验证

- 静态测试中的 Iq 代理阈值与传动效率未标定。测得承重与关节安全包络需要 S05-B-III 的数据和独立复算。13 kg 为名义估计。当前限矩下一项 13 kg 对角构型已观察到起摆被正确拒绝，其可行域需要后续辨识和仿真。
- dot 原 NumPy 分析尚未复跑。AR-15 的目标机整拍时间、异常拍、ISR 嵌套栈、CAN/RTT 并发留待 S07。原 E07 数据档案未定位。
- NEXT 实机参数放行锁保持关闭。dot 复审之前，不能据这批离线结果宣称 S05-A 全部通过。

本轮未提交 Git，未连接调试器、未烧录、未操作实机，未进入 S06。
