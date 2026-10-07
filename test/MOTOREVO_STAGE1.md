2026-10 起文件/符号已重命名，对照 .tmp_rename 映射（已归档至 [test/RENAME_MAP.md](RENAME_MAP.md)）；以下历史验证记录保持原语境。

Motorevo 阶段一交付记录（2026-10-06）

实际工作目录为 `D:/ELECT/dog_monster/dog_test`；任务书中的 `C:/Users/34903/dog_test` 不存在。以开始操作时的工作区内容为基准统计，保留已有修改。未执行提交、分支操作或烧录。

已实现四轮力矩、速度、位置控制，默认失能。`g_motorQZB[0..3]` 对应 LF/RF/LB/RB，FDCAN3 ID 1..4；输入 `mode=1/2/3`，输出 `active_mode=0/2` 分别表示未知/MIT，三种应用模式统一使用 MIT。收到在线失能反馈且观察过 `enable=0` 后，设置模式及有限目标，再置 `enable=1`。位置模式进入 RUN 或 RUN 中切入时会将 `pos` 对齐反馈，随后可写新位置目标。RUN 中三种模式互切当拍生效，不失能、不重写参数 11。

以下阶段一文件变更和构建结果为历史记录，最新补丁结果见文末；行数包含注释和空行。

| 操作 | 文件 | 行数/用途 |
|---|---|---|
| 重写 | `USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.c` | **408 → 120**，统一发送、MIT/Velocity 封包、接收缓存 |
| 重写 | `USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.h` | 198 → 82，静态量程及精简接口 |
| 重写 | `USER_FILE/App/app_motorQZB.c` | **428 → 216**，四实例、六阶段、重武装、保护与急停 |
| 重写 | `USER_FILE/App/app_motorQZB.h` | 95 → 60，直接调试输入输出 |
| 修改 | `CMakeLists.txt` | 移除旧轮应用源，保留 wheel_mix |
| 修改 | `USER_FILE/App/app_scheduler.c` | 直接初始化 Motorevo，2 ms 调度 |
| 修改 | `USER_FILE/App/app_ctrl.c` | 仅移除旧轮头文件和三处注释调用 |
| 修改 | `USER_FILE/App/app_rc.c` | 删除轮控制输出及无用去抖状态/函数，保留腿控制、急停、SC 解码和日志 |
| 修改 | `USER_FILE/App/app_rc.h` | 仅更新 CH3 注释，移除旧轮限幅宏名称 |
| 重写 | `test/test_mw_canQZB.c` | 组件 golden、边界、过滤、缓存和发送返回值 |
| 重写 | `test/test_app_motorQZB.c` | 22 个应用场景 |
| 重写 | `test/test_mwQZB_codec_baseline.c` | 12 组独立参考对照 |
| 重写 | `test/mwQZB_reference.c` | 独立 double 量化及逐位拼包，不包含生产实现 |
| 新增 | `test/mwQZB_reference.h` | 测试专用参考函数声明 |
| 修改 | `test/test_bsp_can.c` | 迁移 Motorevo 集成测试到新 API，保留真实 BSP/HAL 边界验证 |
| 修改 | `test/run_tests.sh` | 移除旧 Wheel 测试和 git 基线提取，增加 FD=0/1 组件构建 |
| 新增 | `test/MOTOREVO_STAGE1.md` | 本交付记录 |
| 删除 | `USER_FILE/App/app_wheel.c`、`USER_FILE/App/app_wheel.h` | 原 304/127 行 |
| 删除 | `test/test_app_wheel.c` | 原 122 行 |
| 删除 | `MOTOREVO_TASK.md` | 按任务要求完成后删除 |

协议层只维护固定缓存并处理编解码，应用层集中处理状态与有限值/限幅。统一发送及失能重试函数消除重复；不保留广播、Servo、运行期节点配置、混控、bringup 或未使用的 all_running/link_kill 接口。保留 kill/release 的短事件锁存，用一个停机等待标志处理失能，无新增第七阶段。

组件要求覆盖矩阵：用例位于 `test/test_mw_canQZB.c`，独立参考补充位于 `test/test_mwQZB_codec_baseline.c`。

| 要求 | 用例 |
|---|---|
| C1 MIT 全零 golden | `mit_vectors`：`7F FF 7F F0 00 00 07 FF` |
| C2 MIT 边界、饱和、非平凡值 | `mit_vectors`：位置上下越界、速度上下越界、增益上下界、负极值力矩、独立参考 |
| C3 Velocity 全零、边界、非平凡值、AC | `velocity_vectors`：16 位速度、12 位增益、固定末字节 |
| C4 状态帧至少四种命令 | `send_vectors`：FA..FE 五命令，七个 FF 和状态 ID |
| C5 发送 ID/长度/FD/BRS、返回值 | `send_vectors`，覆盖默认 FD=1/BRS=0、FD=1/BRS=1、FD=0/BRS=0，以及 FD=0/BRS=1 配置下发送 BRS=0；验证 1/0/-1 透传 |
| C6 手写反馈解码及错误/使能分离 | `feedback_decode`：手写 `12 34 56 78 9A 64 21 03`，两端点、温度、未定义位 |
| C7 接收过滤、参数缓存、计数/时间、一致拷贝 | `receive_filter_and_param`、`feedback_decode`：非法 ID、长度、扩展帧、未注册总线、参数签名、计数、嵌套临界区恢复 |
| C8 参数写帧 | `send_vectors`：`67 0B 02 00 00 00 15 76`，ID=601 |

应用要求覆盖矩阵：用例位于 `test/test_app_motorQZB.c`。

| 要求 | 用例 |
|---|---|
| A1 OFFLINE、20 ms 失能保活、反馈后 IDLE | `offline_keepalive` |
| A2 力矩完整路径、已确认 MIT 跳写、控制字段 | `torque_path`、`mode_switches`、`fault_rearm` |
| A3 位置帧及 RUN 对齐 | `position_path`、`mode_switches` |
| A4 速度首次参数 11=2 确认后使能、MIT 控制字段 | `velocity_path`，`enabling` 辅助断言安全帧先于使能 |
| A5 三模式互切不失能、不写参数、当拍发新模式帧 | `mode_switches`：全部六个方向；`speed_cached_mit`：已确认 MIT 再使能跳过 CONFIG |
| A6 参数 20 ms 重试、500 ms 超时、回包不符 | `parameter_failures`，同时拒绝旧回包和错误 index |
| A7 使能超时、失使能、电机故障、离线、TX | `enabling_retry_timeout`、`motor_and_lost_enable`、`offline_rearm`、`transmit_failures`，TX 覆盖 0/-1 及控制/参数/使能/失能路径 |
| A7 补充失能超时 | `disable_timeout` |
| A8 上电/故障/离线/急停重武装 | `fault_rearm`、`offline_rearm`、`shared_kill`、`kill_pulse` |
| A9 软件限幅、NaN/Inf 不发控制 | `limits`、`nonfinite_and_bad_mode`：力矩 ±3、速度 ±60、速度 kd=[0,2]、位置及增益上下界，六浮点字段逐个检查 |
| A10 清错条件及成功后清零 | `clear_once`：使能时不发、未失能不发、故障下只发一次、失败保留请求 |
| A11 共享急停四轮 FAULT(KILLED) 并失能 | `shared_kill` |
| 补充：取消参数事务、模式确认失效 | `cancelled_config`、`mode_cache_after_timeout` |
| 补充：IDLE 等待失能确认 | `idle_waits_disabled` |
| 补充：四实例隔离、整拍输入快照 | `snapshot_and_four_nodes`：发送第一个电机时修改第二个输入，本拍仍使用旧快照 |
| 补充：时间回绕 | `timer_wrap` |
| 补充：不写零点/Flash、发送在临界区外 | CAN 发送替身对所有应用发送统一断言 |

执行 `bash "test/run_tests.sh"`，使用 `-std=c11 -Wall -Wextra -Werror -O1`，结果全部通过：

| 测试 | 结果 |
|---|---|
| 原算法组件 | 33 场景，1010 断言通过 |
| 原腿电机应用 | 17 场景，3469 断言通过 |
| MW 协议 | 5 场景，47 断言通过 |
| 真实 BSP 集成 | 5 场景，234 断言通过 |
| 独立协议参考 | 12 对照通过 |
| Motorevo 组件 FD=1 / FD=0 | 各 101 断言通过 |
| Motorevo 应用 | 22 场景，2505 断言通过 |

固件构建命令：

```sh
cmake -S "." -B "build/motorevo-stage1" -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build "build/motorevo-stage1" --parallel 4
```

ARM GNU 14.2.1 完成 59 个构建步骤并链接 `build/motorevo-stage1/dog_test.elf`，无编译/链接告警。FLASH 74924 B，DTCMRAM 9464 B。真实目标构建已覆盖全部修改的固件源文件，无需以 stub 语法检查替代。

全仓搜索排除 Drivers、build、.git 后，轮相关引用处理如下：

| 位置 | 处理 |
|---|---|
| app_wheel.c/.h、test_app_wheel.c | 删除整文件 |
| CMakeLists.txt | 移除 app_wheel.c；保留 wheel_mix.c 与 include 目录 |
| app_scheduler.c | include/init/tick 全部改为 Motorevo，周期仍为 2 ms |
| app_ctrl.c | 删除 include、注释任务和注释初始化；其他控制链保持原样 |
| app_rc.c | 删除 g_wheel、WHEEL_*、APP_WHEEL_VMAX 使用及 wheel_command/wheel_update、相关状态；保留 sw_wheel 解码、字段和日志 |
| app_rc.h | 删除注释中的 APP_WHEEL_VMAX 引用，通道常量保留 |
| app_log.c | 原文件已无 g_wheel_vars/轮类型引用，无需修改 |
| test/run_tests.sh | 删除 Wheel 编译/执行段 |
| Componnet/wheel/* | 按禁改约束保留，仍参与固件编译 |
| test/STAGE5.md、STAGE6.md、STAGE6_FREEZE.md | 历史阶段记录保留，其 app_wheel 描述不代表当前实现 |
| next.txt | 用户已有笔记保留，其中 app_wheel.h 路径已过时 |
| MOTOREVO_TASK.md | 完成后删除 |

按开始操作时的 SHA-256 校验，Bsp/*、mw_canSHS.*、app_motorSHS.*、app_legs.*、Componnet/wheel/* 共 18 个现存文件均未变化。本次修改的已跟踪文件通过定向 `git diff --check`。

需审查的解释与未验证项：

- 手册本地 Markdown 的 Velocity 一节（581 行起）明确速度字段 16 位，因此使用 65535；MIT 速度及各增益/力矩的 12 位字段使用 4095。任务中“其余 4095”按字段位宽解释。
- 手册单播表 Kp 低位文字误写 Byte4，广播零值示例末字节误写 00；按字段位栏和明确的 Byte7=AC 要求实现，与原已验证分支一致。
- `mwQZB_init(bus)` 注册整条总线，ID 1..8 均有缓存；“未登记”按未初始化总线或范围外 ID 处理，无逐 ID 注册接口。应用仅控制 ID 1..4。
- 离线按状态定义进入 OFFLINE，故障码为 OFFLINE；不按测试条目中的统称进入 FAULT。ENABLING 保持安全控制帧及周期使能，其余非 RUN 阶段周期失能。
- 停机等待期间 phase 保持原阶段，通过内部 stopping 标志禁止控制发送；失能确认后回 IDLE。用于满足六阶段约束及 DISABLE_TIMEOUT。
- 启动时模式未知，首次必须写参数并等确认；“已是 MIT 跳过”只适用于本次运行中已收到确认且未离线/开始新参数事务的情况。
- 参数协议没有事务号，仅按新回包计数、index 和 raw 确认；不支持其他发送者同时修改参数 11。
- `kill()/release()` 保留短事件锁存；直接写共享 g_motorSHS_kill 或 g_motorQZB_kill 须保持至少一拍，解除后仍需 enable 先 0 再 1。共享急停中途置位由下一次 tick 处理。
- 输入快照由短临界区保护，但关中断不能暂停外部调试器；多字段编辑宜在 enable=0 时完成。
- ±3 Nm 限制的是力矩目标输入，不是位置/速度闭环的最终输出扭矩；电机内部 Torque Limit 仍为 18 Nm。零目标量化仍有协议固有的截断误差。
- 已完成主机与目标编译验证；未烧录、未测真实反馈/总线时序和电机响应，留待用户审查后实机验证。

阶段一审查补丁（MOTOREVO_TASK2，2026-10-06）

- 位置输入改为 pos_kp/pos_kd，速度输入改为 vel_kp/vel_kd/vel_ki；删除共用 kp/kd/ki。四台电机初始化增益分别为 5.0/0.2 和 3.5/0/0.002，均由可覆盖宏配置，待实机整定；仍默认力矩模式、失能。
- 位置发送增益软限幅为 kp=[0,5.0]、kd=[0,0.5]；速度增益保留协议量程，力矩帧增益仍为零。此限幅不改变电机内部 Torque Limit=18 Nm。
- 仅 OFFLINE→IDLE 转换新增清除 OFFLINE 故障码；FAULT 锁存及 enable=0→1 重武装流程保留。
- 应用测试更新为 25 场景、3703 条断言全部通过；新增 gain_defaults、position_gain_limits、motor_fault_rearm，并扩展 nonfinite_and_bad_mode，八个浮点输入逐项覆盖 NaN、正负 Inf。独立参考核对默认/限幅增益、负增益、速度 kp=100 和力矩零增益；offline_rearm 验证恢复后 fault=NONE。
- 重新执行 bash "test/run_tests.sh"，全部套件通过，其余套件结果与上表一致。沿用上述 CMake/Ninja 命令完成 ARM GNU 14.2.1 增量编译与链接，无编译/链接告警；FLASH 75100 B，DTCMRAM 9496 B。
- 补丁仅修改 app_motorQZB.c/.h、test/test_app_motorQZB.c 和本记录，并按要求删除 MOTOREVO_TASK2.md；保留工作区已有改动，未提交、未烧录，无任务偏离。

轮电机补丁 3（MOTOREVO_TASK3，2026-10-06）

- MWQZB_USE_FD 默认仍为 1；新增可覆盖的 MWQZB_USE_BRS，默认 0。统一发送入口使用 `.brs = (MWQZB_USE_FD && MWQZB_USE_BRS)`，经典 CAN 始终不置 BRS。实机依据由任务提供：本硬件发送 5M 数据段导致 bus-off，整帧 1M 稳定；电机 Protocol Type=0 不变，反馈仍可为 BRS 帧，RX 不受影响。CubeMX/FDCAN3 配置未修改。
- 仅在 FAULT→IDLE 的 enable=0、反馈失能重武装分支新增 fault=NONE；故障期间锁存、clear_error、离线恢复及其他阶段语义保持原样。生产修改集中于现有发送入口和状态转换，遵循 KISS/DRY，不扩展接口。
- 组件保留全部原用例，以默认宏、MWQZB_USE_BRS=1、MWQZB_USE_FD=0、MWQZB_USE_FD=0/MWQZB_USE_BRS=1 四种配置运行，各 106 断言通过。最后一种配置额外验证 BSP 的 FD/BRS 约束。
- 应用 motor_fault_rearm 验证未失能或 enable=1 时 MOTOR 继续锁存，重武装回 IDLE 后清为 NONE；clear_once 验证清错只发送一次、故障未消失前仍锁存，反馈清错后回 IDLE/NONE；offline_rearm 原断言保持通过。应用发送替身与真实 BSP 集成发送断言改为 BRS=0，BRS 接收用例保留。
- `bash "test/run_tests.sh"` 全部通过：原算法 33 场景/1010 断言，腿电机 17/3469，MW 5/47，BSP 5/234，独立参考 12 对照，Motorevo 组件四组各 106，应用 25/3707；编译使用 -Wall -Wextra -Werror。
- `cmake --build "build" --parallel 4` 编译并链接成功，无告警；FLASH 75100 B，DTCMRAM 9496 B。`build/dog_test.elf` 大小 2200956 字节，修改时间 2026-10-06 16:59:14 +08:00。
- 按本次工作区基线核对修改范围；未改 Bsp、fdcan.c、mw_canSHS.*、app_motorSHS.*、app_legs.*，未提交、未烧录。按任务要求删除 MOTOREVO_TASK3.md。无任务偏离；增加 FD=0/BRS=1 测试作为边界补充。

轮电机补丁 4（MOTOREVO_TASK4，2026-10-06）

- 三种应用模式的电机目标均为 MIT（参数 11=2）。首次未知模式仍经过 CONFIG 写入并核对新回包；已确认 MIT 时跳过 CONFIG。RUN 中六方向切换不发失能或参数帧，同拍更新 requested 并发送新模式内容；切入位置模式同步对齐本拍快照和公开 pos。ENABLING 仍发送反馈位置及其余全零的安全目标，进入 RUN 时同步 requested。
- 速度帧为 MIT(pos=0, vel=限幅目标, kp=0, kd=限幅 vel_kd, tq=0)，不依赖饱和位置反馈。删除 App 的 vel_kp/vel_ki 字段、检查、默认宏和初始化；vel_kd 默认 0.3，软上限 2.0，单位 Nm/(rad/s)，待实机整定。速度软限幅改为 ±60 rad/s：直径 115 mm，2 m/s≈34.8 rad/s，通信范围 ±65 rad/s≈3.7 m/s。位置增益限幅、默认力矩模式及 enable=0 保留。
- 测试先按新语义修改并确认旧实现失败，再修改实现。独立参考核对 MIT 全字段；覆盖首次确认、缓存 MIT 再使能、六方向连续切换及下一拍目标、正负饱和反馈、CONFIG/ENABLING 期间改模式、速度及 kd 限幅、六个剩余浮点输入的 NaN/±Inf，以及速度模式 vel_kd=NaN 禁止控制发送。反馈位置沿用原测试 float 往返 1 LSB 容差，其余字段严格逐字节比较。原参数缓存失效用例改用离线触发重新确认，继续验证参数超时后不能复用旧确认。
- bash "test/run_tests.sh" 全部通过：算法 33 场景/1010 断言，腿电机 17/3469，MW 5/47，BSP 5/234，独立参考 12 对照，Motorevo 组件四组各 106，应用 28/3718；主机编译 -Wall -Wextra -Werror。
- cmake --build "build" --parallel 4 编译、链接成功，无告警；FLASH 74828 B，DTCMRAM 9464 B。build/dog_test.elf 大小 2200680 字节，修改时间 2026-10-06 17:59:12 +08:00。
- 仅修改本次允许的四个文件，按要求删除 MOTOREVO_TASK4.md；mw_canQZB.* 未改，mwQZB_pack_vel 保留不动，仅 App 不再调用。Bsp、fdcan.c、mw_canSHS.*、app_motorSHS.*、app_legs.* 未改；保留已有工作区改动，未提交、未烧录。
- 风险与边界：RUN 切换不再有失能空档，但速度/力矩目标立即生效，可能产生力矩阶跃；位置对齐使用已饱和的 ±12.5 rad 反馈，这是已知限制，本任务不解决。kd 软限幅不保证输出力矩小于 3 Nm，电机内部 Torque Limit=18 Nm 另有保护。已验证软件与固件构建，未进行实机测试。无任务偏离。
- 实现沿用现有状态机与统一 MIT 封包路径，避免新增状态或重复协议实现（KISS/DRY）；仅保留本任务需要的增益输入（YAGNI），应用负责模式策略、协议层负责封包的职责边界保持不变（SOLID）。

轮电机补丁 5（MOTOREVO_TASK5，2026-10-06）

- 根据用户提供的实机空载整定结果，将 APP_MOTORQZB_VEL_KD_DEFAULT 从 0.3f 改为 1.0f，覆盖补丁 4 的默认值；APP_MOTORQZB_VEL_KD_LIMIT 保持 2.0f。2 号电机 MIT 速度模式 5 rad/s 阶跃稳态约 4.80 rad/s，上升到 90% 约 24 ms；稳态速度误差≈负载力矩/kd，空载 0.2 Nm 时约 0.2 rad/s。零速保持的蠕动速度≈外力矩/kd，落地后需复调。大阶跃需由上层斜坡限制，否则 kd×Δv 会冲到电机力矩上限；实测 kd=2.0、20 rad/s 阶跃峰值已达 14~16 Nm，接近 18 Nm 上限。
- 位置默认 kp=5.0f、kd=0.2f 保持不变；空载 0.5 rad 阶跃上升约 100 ms、超调约 6%、稳态误差约 0.02 rad。位置反馈在 ±12.5 rad 饱和，位置模式仅用于单轮台架调试。
- 四台电机实测空载转速均在约 9.05 rad/s 出现与 kd、目标速度无关的上限；原因待确认（怀疑母线电压限制），上层速度指令需按实际供电确认后设置。本次只补充注释，不新增宏或修改速度限幅。
- test/test_app_motorQZB.c 的默认值断言及默认帧参考已引用宏，无硬编码 0.3，无需修改；其余测试原样保留。执行 bash "test/run_tests.sh" 全部通过：算法 33 场景/1010 断言，腿电机 17/3469，MW 5/47，BSP 5/234，独立参考 12 对照，Motorevo 组件四组各 106，应用 28/3718；主机编译使用 -Wall -Wextra -Werror。
- cmake --build "build" --parallel 4 重新编译受影响目标并链接成功，无编译/链接告警；FLASH 74828 B，DTCMRAM 9464 B。build/dog_test.elf 大小 2200680 字节，修改时间 2026-10-06 18:10:32 +08:00。
- 仅修改 app_motorQZB.h 和本记录，并按要求删除 MOTOREVO_TASK5.md；未提交、未烧录，未执行新的实机测试，无任务偏离。沿用既有默认宏及测试参考（KISS/DRY），不扩展接口或引入新机制（YAGNI），应用与协议层职责不变（SOLID）。
