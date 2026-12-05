# F00 基线与输入溯源

起点为 `control/adaptive-qp`，HEAD `66c78ce1a4070a08690c4380864423af30b48ec0`。起点包含未提交的 S05-A 实现。冻结源码与起点的 USER_FILE、tools、tests 逐文件一致。初始状态、差异、构建和测试日志见包内 baseline。工作区已有 openocd_rtt.cfg 空行差异和 temp.txt，均保留。

`xdg-user-dir DOWNLOAD` 返回 `/home/monster/下载`。所需材料实际位于 `/home/monster/.local/share/Trash/files/`，以只读方式访问。S01/S02 调查为工程背景，S03 与 S03-B 提供闭链、支撑控制、估计和步态依据，S04 提供接口、时序、部署、遥测与验收合同。以 S04、审核反例和本轮人工约束共同限定改动。

| 输入 | 采用范围 |
| --- | --- |
| S01_MCU_Investigation.md、S02_MuJoCo_Investigation.md | 500 Hz、轴序、共享 C 边界 |
| S03_Research_and_Experiments.zip、S03_B_Research_and_Experiments.zip | 运动学、二维主动反力、24 行约束、Swing 接口、L6 与对角步态 |
| S04_Research_and_ARM_Deployment.zip | 八份设计、interface/ctrl_core.h、ARM/OSQP 配置、242 帧语料 |
| S05_A_Independent_Audit.zip、S05_A_AUDIT_SUMMARY.md、AUDIT_ISSUES.csv | 评审冻结树、原断言、复现与验收表 |
| S05_B_I_Research_and_Identification.zip、S05_B_II_Acquisition_Preparation.zip | 参数来源、数据解释、辨识与采集范围 |
| E01、E02、E03、E04、E06 原历史目录与 ZIP | 已有观测，E04 单独计算历史 RF 构型范围 |
| E05、E07 | E05 按 B-II 延后，E07 原实验档案未定位，使用 B-I/B-II 的摘要佐证 |

归档通过 ZIP CRC 检查，SHA256 见 input-sha256.txt。原始归档未写入。已纳入的 OSQP 生成源码及许可证和原 QP 语料保持原位置与内容。

基线 ARM GCC 13.2.1，C11/CMake/Ninja，LEGACY 及 NEXT Debug 构建成功。原宿主 3/3、DWT、Wheel、SHS、UART、Telemetry 17/17。dot 冻结 R02/R04、R05/R06、R07 的预期旧问题由原夹具复现。R03 C 矩阵输出已复跑，原 Python 数值夹具依赖 NumPy，沿用归档的冻结数学结果并单独提供本轮标准库回放。
