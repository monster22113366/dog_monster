# S05-A 四足控制器工程交付

LEGACY 是默认构建。NEXT 已接入原 TIM6 腿任务位置，主机可运行同一份控制核心。当前 MCU 参数表包含历史几何与离线试验参数，板载承重观测尚未完成资格确认，NEXT 固件因此只允许 PASSIVE。STAND、TROT 和异常退出的算法路径已在宿主模型运行。

## A00 基线和研究资料

开始于 control/adaptive-qp 的 66c78ce1a4070a08690c4380864423af30b48ec0。工作区只有未跟踪的 temp.txt，与 S04 快照一致，该文件保留。ARM GCC 13.2.1、CMake 3.28.3、Ninja 1.11.1，Debug 使用工程既有 Cortex-M7 hard-float 配置。基线保存于 build/s05-a/baseline。

xdg-user-dir DOWNLOAD 返回 /home/monster/下载。指定文件齐全，无编号冲突，三个 ZIP 的 CRC 检查通过。研究资料解包到 /tmp/dog-s05-research.NRTYvm。build/s05-a/evidence 保存原始档案和报告的 SHA-256 及归档清单。

| 原始资料 | 实施引用 |
|---|---|
| S01_MCU_Investigation.md 与 S02_MuJoCo_Investigation.md | TIM6、SHS、RC、时标和遥测基线，主机/MCU 共源边界 |
| S03_SUMMARY.md 与 S03_Research_and_Experiments.zip | S03.01–.08 的运动学、VMC、摆动、估计模型及原始 48 帧 |
| S03_B_SUMMARY.md 与 S03_B_Research_and_Experiments.zip | B01/B02 主动反力与固定矩阵，B03 对角步态，B04 观测边界与夹具，B05 方案及待辨识项 |
| S04_SUMMARY.md 与 S04_Research_and_ARM_Deployment.zip | 八份工程设计、interface/ctrl_core.h、experiment/README.md、生成源码与许可、ARM ELF/MAP/工具链、完整 242 帧及恢复夹具 |

参考原 S04 ARM 独立工程核对了编译、链接和资源。实际 MCU 固件使用本工程启动文件和链接脚本。仅纳入集成所需的生成代码、许可、语料与异常夹具。

## A01–A07 源码与调用链

| 新增或修改 | 内容 |
|---|---|
| USER_FILE/Componnet/control/ctrl_core.h/.c、ctrl_internal.h | 纯 C 接口、拍号和零位代次、求解及短时备用输出 |
| ctrl_math.h/.c | 轴映射和单位转换、复用 leg_kin 的 FK/IK/J、PD 速度逆解与 DLS |
| ctrl_support.c、ctrl_qp.h/.c | 世界力基、二维摩擦楔、8×24 CSC、六维 wrench 与 OSQP 事务 |
| ctrl_estimate.c、ctrl_gait.c | KF 倾角、惯性传播和支撑足修正、四态对角步态 |
| ctrl_trial_config.h/.c、control/CMakeLists.txt | 试验参数与共享目标 |
| control/third_party、tests/control/corpus | S04 原样 OSQP、QDLDL、许可证和两套 NPZ |
| USER_FILE/App/app_legs_next.h/.c、app_legs.c、app_ctrl.c、app_config.h | 编译选择、原零位与安全、DWT、观测快照和输出发布 |
| CMakeLists.txt、CMakePresets.json | LEGACY/NEXT 预设、NEXT 局部优化和迭代上限 |
| tools/telemetry/generate.py、telemetry_next.json | NEXT 专属 V1 遥测，两个 25 Hz 分组 |
| tests/control、tests/telemetry/test_pipeline.py | 数值、阶段、故障、日志及 App 联锁测试，黄金帧测试配置修复 |

TIM6 DWT → 本拍 IMU 和按分频更新的 RC → Legs 取上一拍 SHS 发布快照与旧零位 → L6 → L2 → L3 → App 审核候选、限矩并转换转子目标 → SHS。核心轴序为 LF/RF/LB/RB 内 HIP/KNEE，SHS 下标为 1/0、3/2、5/4、7/6。观测年龄表示软件首次看到缓存的新序号，CAN 与传感器物理采样时刻目前不可知。命令反馈可标 App 接受/裁限，逐轴 CAN 入队、对端确认和实际力矩仍未知。

B 系为前/左/上，W 系 +z 向上，腿平面前/下。支撑力基由姿态旋转后的腿平面和独立世界法向构造。平地是本次参数明确记录的先验。α 进入法向 cap，执行器行考虑 τ₀，QP 力矩使用 −Jᵀf。全六维物理残差、加权残差和求解器残差独立输出。被动侧向反力仍未知。摆动使用 J(q_des)，DLS 或限速退化后以同一个有界关节切步生成 q/dq。位置和速度均进入 PD。

Touch、Load、Static 独立表达未知与有证据。静止和近地只给触地先验，Load 需要带资格的双轴转子力矩观测。慢 Iq 仅为可选补充，现场未提供经过资格确认的负载观测。支撑足融合先使用惯性预测及成组创新检查，共模滑移仍可能通过一致性检查。航向和相对位置均无绝对参照。

TROT 在 STANCE 内卸载，由剩余对角的当前约束与承载残差授权，预检查构造保守的同法向力见证并检查附加竖向裕量。没有修改主 QP 工作区。零速可起摆，步频、占空比、步幅和抬脚高度在新一步边界提交。摆动到搜索/加载保留 p/v 交接。实机立起、机械落地释放条件及接触阈值仍需辨识和闭环验证。

普通 QP 故障可在试验配置的 6 ms 窗口内使用当前约束重新验证的备用反力。旧世界反力先投影至当前腿平面，重新查硬约束和关键 wrench 残差。连续故障退出上限 8 ms，无合法备用则请求退出。急停或关键反馈错误本拍撤销输出。当前 NEXT 迭代上限默认 160，可配置 1–4000；候选提交门限为自 TIM6 入口起 1300 µs，属于待验收参数，超时检查无法中断同步求解。

NEXT Group 8 包含模式、足相位、接触、年龄、DWT 五阶段、QP 与 wrench 数据，Group 9 包含摆动 q/dq 和关节力矩。两组共新增理论帧流量 11,975 B/s，含 V1 帧开销。原 Ctrl 组记录整个控制拍，NEXT 普通拍与阶段/模式切换拍峰值另行记录，范围到 NEXT 发布完成，后续 SHS 与 RTT 不在该子区间内。

## 编译、测试及资源

```bash
cmake --preset Legacy && cmake --build --preset Legacy
cmake --preset Next && cmake --build --preset Next
cmake -S tests/control -B build/s05-a/host -G Ninja
cmake --build build/s05-a/host
ctest --test-dir build/s05-a/host --output-on-failure
python3 tests/control/history.py build/s05-a/host/next_history captures/20261205_144914_486595_standtest4
python3 tests/telemetry/test_pipeline.py
```

- 基线与最终 LEGACY Flash 加载字节和 schema 逐字节一致。LEGACY 无求解器符号。
- 宿主三项测试通过。包括 FK/IK、Jacobian 数值差分、虚功、工作空间、仅速度误差 PD、DLS、侧倾摩擦和六维残差、空载拒绝、容量拒绝、卸载回撤、原地 TROT、搜地超时、停步和过龄，及原 App 联锁相关的未辨识参数禁用测试。
- 完整 QP 回放 242 帧。240/240 可行、真不可行及非有限各一帧得到预期分类。独立重算最大力违规 0.0000644 N、最大力矩违规 0.0000809 Nm、目标差最大 0.00000214。回放上限 4000，观察最大 155 次。迭代限、矩阵部分更新后的向量失败及完整恢复通过。
- 历史日志回放 57,710 拍，其中 57,698 拍姿态有效、46,705 拍八轴皆有效、11,005 拍缺至少一轴。原始记录未提供带资格的实测力矩，回放没有把任何足判为承重。B04 合成示例复跑，包含共模滑移反例。
- DWT、SHS、Wheel、UART 和遥测 17/17 通过。开始时遥测 16/17，现场配置关闭 kf_r 和 gyro_raw 导致固定黄金帧变短。只修正测试临时配置，原断言与现场采集配置保留。各项日志、CSV 和 SHA-256 在 build/s05-a。

| 构建 | Flash B | DTCM B | RAM_D2 B |
|---|---:|---:|---:|
| 实施前与 LEGACY | 79,760 | 80,672 | 32 |
| NEXT 局部 -O2 | 116,252 | 93,264 | 32 |
| NEXT 局部 -Og | 117,964 | 93,264 | 32 |
| NEXT 局部 -Os | 112,548 | 93,264 | 32 |

NEXT -O2 增加 Flash 36,492 B、DTCM 12,592 B。OSQP 的 trial_* RAM 为 7,592 B，其中 .data 5,224 B、.bss 2,368 B。NEXT 核心状态 512 B、当前拍工作区 2,096 B、输入 1,720 B，另有诊断和接受反馈。ELF 确认 v7E-M 与 VFP 寄存器参数 ABI，未链接通用堆分配符号。

NEXT -O2 的编译器单函数栈结果包括 app_legs_tick 1152 B、app_legs_next_step 88 B、ctrl_step 136 B、容量检查 192 B、ctrl_osqp_solve 264 B、osqp_solve 64 B。实际还要叠加调用者、库函数、中断嵌套和 FPU 压栈。1024 B 是链接器预留下限，实际 _ebss 为 0x20016650、_estack 为 0x20020000，相差 39,344 B 地址空间。容量检查改为小型独立见证，避免在其调用栈上再建整帧。各档 .su 汇总在 build/s05-a/evidence。没有实机栈高水位或最坏执行时间测量。两套常规构建的 ELF、MAP 位于 build/Legacy 与 build/Next，比较构建位于 build/s05-a。NEXT 关闭 RTT 的构建也通过。归档 OSQP 源在 ARM 的现有检查选项下仍有生成初始化项和未用函数等编译警告，生成源码保留原样。

## 参数及后续验收

- S05-B 需提供质量、质心、惯量、铰点与 IMU/足端外参、传动比及符号、折叠角、工作空间和真实关节限位。当前 13.3 kg 是历史假设，几何沿用历史值，摩擦、支撑力、安全限值、增益与超时属于试验值。
- S05-B 需提供 CtrlEffortLimit 的真实温度和电压适用范围、转子力矩常数和效率/回差、独立可确认的承重观测与信号年龄。必须验证基于现有传感器的立起承载建立过程和机械卸载释放条件。
- S06 共源闭环检验非零速度、反向、提前与延迟触地、共模滑移、失联和两组对角的轨迹/力矩连续性。现有软件测试是合成输入和日志回放，历史 MuJoCo 与辨识工程保留。
- S07 在后续授权与参数审核后测普通拍、起摆与换相、失效、最坏收发工况下的矩阵重分解与求解、500 Hz ISR 和栈峰。对照实际 CAN、RTT 负载与合规动作。在这些结果确认前，NEXT 是离线验收构建。
