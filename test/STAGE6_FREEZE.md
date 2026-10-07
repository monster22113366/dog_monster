2026-10 起文件/符号已重命名，对照 .tmp_rename 映射（已归档至 [test/RENAME_MAP.md](RENAME_MAP.md)）；以下历史验证记录保持原语境。

# 阶段 6 阻断修复与最终冻结

**PASS：架构可以冻结。** 本报告关闭 STAGE6.md 中的三个问题；原报告保留为历史记录。

唯一行为基线仍为 `sim-baseline^{commit}=f3057768519a2c6e1dff3899f6b0bbdca0dc5d4d`。没有提交、分支操作、算法调优或硬件验证。冻结是本轮代码架构验收结论，不代表实机已经验收。

## 三个 Issue

| Issue | 结果 | 最小修复及必要性 | 行为与验证 |
|---|---|---|---|
| Wheel 大临界区 | PASS | 原正常控制锁覆盖 mix→phase→ramp→方向及四轮目标，Bringup 锁覆盖限幅和浮点目标；改为短输入复制、故障共享状态更新。避免浮点控制延长 PRIMASK 屏蔽 | 保持计算顺序/表达式，改变共享输入采样边界；本拍用快照，后续输入下一拍生效。新增 5 场景、233 断言；原/新代码共同输出断言通过，静态规范化表达式一致 |
| Motor 直接 HAL 时基 | PASS | include 改 bsp_time.h，HAL_GetTick 改已有 bsp_millis，不新增抽象 | 平台内部仍返回同一 HAL tick，uint32_t 毫秒/回绕/同拍统一 now 不变；所有 timeout/watchdog 表达式及常量不变，17/3469 通过 |
| Wheel 过时注释 | PASS | app_ctrl 改为 FDCAN3 已接入通用 BSP，待实机空载验证，暂不启用 | 注释修改无行为影响；任务项仍注释，main Bringup 调度未改，clean build 通过 |

此外只同步两处与临界区修复直接相关的生产注释：Wheel 的输入/上下文说明，以及 app_motorQZB.h 将“多字段输入必须加锁”明确为“跨执行上下文更新须加锁，同上下文串行无需加锁”。没有修改 Motorevo App 实现。

## 真实共享关系

| 数据 | writer | reader | 本轮处理 |
|---|---|---|---|
| g_wheel.mode/fwd/yaw/vmax/use_phase | TIM6 的 RC；Wheel 故障分支也写 mode | Wheel；Bringup 只读取 mode | 正常入口短锁复制 mode、混控输入、use_phase、kp/ki；Bringup 短锁把 mode 判断结果复制到 blocked |
| g_wheel.kp/ki | 初始化及调试器 | Wheel | 与其他输入一起复制；PRIMASK 不保证外部调试器多字段写入的原子性 |
| g_motorQZB command/enable/mode | Wheel 与 App 中性位置对齐 | App Motorevo | 当前 main Bringup→App 串行；CAN ISR 不访问此对象，无须新增输出提交锁 |
| g_motorQZB feedback/phase/fault | App 从 Component snapshot 发布 | Wheel/Bringup | 当前同一主循环，不是 CAN ISR writer；普通展示/目标计算不加锁 |
| g_wheel_bringup command/debug | 初始化、Live Watch、main Bringup | main Bringup/调试器 | 无固件 ISR writer，移除整个函数的大锁；stats 的一致复制单独保护 |
| g_legs.mode、私有 trot_clock/phase | TIM6 Legs | 正常 Wheel tick | 正常 tick 预定同 TIM6，当前未调度；phase 函数在锁外，不新建接口 |
| s_speed、ready/running/origin、Bringup active/mode | Wheel 自身 | Wheel 自身 | 普通状态，不增加锁；不允许并发调用两个控制入口 |
| g_wheel 输出/debug/日志影子 | Wheel | 调试/日志 | 不是 ISR 控制输入；四轮浮点展示移出锁 |
| kill 标志/epoch | RC 共享急停、App kill API | App | 保持原安全路径，本轮不修改 |

normal tick 仍未接入调度，不能将本次修改解释为批准启用。如果将来改变执行上下文或让两个入口并发执行，必须另行审查，而非依赖当前单上下文前提。

## 输入快照和输出

正常 Wheel：短锁内 check_fault、复制 mode/fwd/yaw/vmax/use_phase/kp/ki；解锁后严格保持 mix→phase→ramp→direction→command 顺序；App tick 后仅在短锁内再次处理故障模式，反馈方向换算/展示在锁外。check_fault 的四节点判断和最多四个 enable 清零是有限的简单状态更新，不含浮点控制。

Bringup：短锁只读取 g_wheel.mode 并发布 blocked，本拍使用此结果；关闭、模式切换、限幅、MIT/Velocity/位置目标和 App tick 均在锁外。RC 可以更早抢占，但不写 g_motorQZB 或 Bringup 状态；急停仍由原 App kill 机制检查。本轮不改变模式条件、enable 条件或 fault fallback。

同上下文直接发布 g_motorQZB，不为了形式上的 snapshot/commit 再复制整组结果。BSP stats 只在短锁内取一致计数，统计组合/展示在锁外，不参与控制。

## 全部平台临界区清单

下表涵盖生产代码直接 bsp_critical 调用及 App 的 lock/unlock 包装。均无 delay、busy wait、日志或阻塞调用。

| 位置/用途 | 共享 writer → reader | 临界区操作 | 循环/浮点控制/阻塞 |
|---|---|---|---|
| mwSHS_snapshot | CAN ISR cache → Motor App | 完整节点复制 | 无显式循环，无浮点计算，无阻塞 |
| mwQZB_snapshot | CAN ISR cache → Motorevo App | 完整节点复制 | 同上 |
| MR submit | CAN ISR generation → TX 调用者 | 读 generation、非阻塞 bsp_can_send、成功后记录 baseline | 下层有限 payload 写循环；无浮点控制、无等待。保留阶段 4 correctness boundary |
| Wheel 首段 | RC 输入/共享模式 → Wheel | check_fault + 少量字段复制 | 固定最多 4 节点检查及 4 次失能更新，无浮点计算、无阻塞 |
| Wheel 后段 | App feedback/phase 与共享模式 → Wheel/RC | check_fault | 同上；反馈浮点换算已移出 |
| Bringup 入口 | TIM6 RC mode → main | 读取模式并写 blocked | 无循环、浮点或阻塞 |
| Bringup stats | BSP ISR/TX counters → main diagnostics | 复制小 stats 结构 | 无显式循环、浮点或阻塞 |
| App publish | App 输出 → 上层读取 | phase/fault/mode/feedback/计数复制 | 无显式循环、浮点或阻塞 |
| App motor_step 输入 | 上层命令/kill API → App | 读取毫秒、command/mode/enable/clear/kill epoch | 无循环、浮点或阻塞；bsp_millis 只是 tick 读取 |
| App clear_error 消费 | 上层 clear 请求 ↔ App | 成功后清一个标志 | 无循环、浮点或阻塞 |
| App WAIT_ENABLE 位置对齐 | App → 上层 command | 单浮点字段赋值，不是浮点运算 | 无循环、浮点控制或阻塞 |
| App kill | kill 调用上下文 → tick | 置标志、递增 epoch | 无循环、浮点或阻塞 |
| App kill_release | release 调用上下文 → tick | 清标志，保留 epoch | 无循环、浮点或阻塞 |
| App all_running | App phase/epoch → 查询者 | 读取 kill、逐节点检查 | 当前 4 节点、默认容量 8 的短循环，无浮点或阻塞 |

bsp_critical 保存进入前 PRIMASK，仅在原值为 0 时恢复开中断。本轮未修改它，也未扩大 MR submit；submit 的帧构造仍在锁外，HAL FIFO enqueue 只检查队列、写 Message RAM 和 TXBAR。

## Component 公共接口小审计

`mwQZB_command_valid` **保留 public**。生产调用者 `app_motorQZB.c` 在未实际发送控制的路径检查动态命令，保持 BAD_COMMAND 先于模式退出/LOST_ENABLE；真正 RUN 发送路径由 mwQZB_control 自己检查，App 不重复检查。直接私有化会破坏该安全策略，符合本轮“有合理外部调用者则保留”的条件。

mw_canQZB.c/.h 本轮完全未改；format_valid 保持，node_index 未优化，quantize/dequantize、pack/decode、submit、param_send 及其他 helper 均保持。没有协议、generation 或 snapshot 变化。

## 测试与构建

执行 `test/run_tests.sh`；原测试逻辑不变，新增 test_app_wheel.c 使用真实 wheel_mix 算法及简单 App/BSP 替身，不引入生产 hook。

| 测试 | 场景 | 断言 | 失败 |
|---|---:|---:|---:|
| Motor | 17 | 3469 | 0 |
| MW | 5 | 47 | 0 |
| BSP/FDCAN3 | 5 | 237 | 0 |
| 算法组件 | 33 | 1010 | 0 |
| 原始 Codec | 6 | 27 | 0 |
| Motorevo Component＋广播 | 6 | 3418 | 0 |
| Motorevo App | 31 | 1054 | 0 |
| 新 Wheel | 5 | 233 | 0 |
| 总计 | 108 | 9495 | 0 |

Wheel 覆盖 drive/phase/ramp/direction、制动、整组故障失能、Velocity/MIT torque/MIT position Bringup、位置原点/限幅/关闭，以及复制输入后改变共享输入仍使用本拍 snapshot。混控/phase/ramp 边界及 App tick 断言 PRIMASK=0；Bringup 浮点区通过逐行静态审计确认无锁。

同一测试 harness 的 0～3 场景也链接本轮修改前 Wheel 源运行，关闭仅针对新边界的 PRIMASK 断言后，共同的控制输出断言全部通过。第 4 场景专门验证新快照行为，不要求旧实现支持它。临时参考源/二进制均在 ignored build 下，不作为新的行为基线。

新目录构建命令：

```text
cmake -S . -B build/stage6-freeze -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build/stage6-freeze --parallel 4
```

ARM GCC 14.2.1，60 步通过，FLASH 79276 B、DTCMRAM 10856 B。测试输出：build/stage6-fix-tests.txt。构建后仅补充 App 头文件注释，不影响翻译单元语义。

## 最终对照与冻结范围

- 再次与 sim-baseline 对照：Dog→Legs 归一化后代码一致；pid/leg_kin/vmc/gait/wheel_mix 一致；CubeMX FDCAN、TIM、IRQ、ioc 一致。
- 本轮 Wheel diff 仅输入局部变量、临界区位置及解释性注释。逆向规范化 snapshot 变量后，normal 控制表达式一致；Bringup 去临界区调用后函数体一致。结合阶段 6 已完成的 tag 对照，没有非批准算法差异。
- Motor diff 只有时间接口与说明；timeout/watchdog/状态机不变。app_ctrl 只有注释。
- 协议 Component 未改，固定 tag Codec 与 Component/broadcast 回归继续通过；MIT/Servo/Velocity、CAN ID、FD/BRS、参数协议、generation 边界均保持。
- 生产源码未重新引入 app_dog、旧 FD BSP/port、ranges_verified、旧 snapshot/RX App 入口；Motor 无直接 HAL include/GetTick，过时 FDCAN3 注释已消除。历史报告不清洗。
- 累计批准差异仍见 STAGE6.md：命名/分层/物理 bus2、提交边界修复、正常启动删除范围核验及诊断口径迁移。本轮额外只改变 Wheel 共享输入复制与中断屏蔽范围，不改控制算法或参数。

尚需实机验证：新临界区的最坏延迟/总线负载，RC 抢占及急停，空载 Bringup 的方向/量程/模式切换，以及三路 CAN、bus-off、断线/rearm 等原清单。协议文档歧义与人工确认静态 range 的要求保留，不属于本轮算法修正。

三个 Issue 全部 PASS、完整回归零失败、clean build PASS、基线/协议/旧符号验收通过。当前架构冻结，到此停止，不继续 helper 清理、通用 Motor 抽象、算法修改或参数调优。
