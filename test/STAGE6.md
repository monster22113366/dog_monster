2026-10 起文件/符号已重命名，对照 .tmp_rename 映射（已归档至 [test/RENAME_MAP.md](RENAME_MAP.md)）；以下历史验证记录保持原语境。

# 阶段 6 最终架构审计

结论：**FAIL：仍存在必须修复的问题**。完整回归和干净构建通过，但不能据此宣布架构冻结。阶段 6 未修改生产代码或测试逻辑；新增本报告，保留已有工作树修改，不提交、不创建分支。未进行硬件验证。

唯一行为基线与当前 HEAD 均为 `f3057768519a2c6e1dff3899f6b0bbdca0dc5d4d`。`sim-baseline` 是 annotated tag，此处记录其解引用 commit，不是 tag object。阶段 2～5 的实现仍是未提交工作区，不能将其当作新的行为真值。

## 冻结阻断与遗留项

1. `USER_FILE/App/app_wheel.c:124` 至首次 leave，以及 `:225` 至 Bringup 最后 leave，PRIMASK 临界区覆盖混控、phase、ramp 或四轮浮点目标/位置限幅计算。它们来自基线旧 port 临界区，阶段 5 原样迁移，不是新算法回归；但不满足本阶段明确要求的短临界区范围。未测得具体中断延迟，不能宣称已发生丢帧或超时。正常 Wheel tick 未调度，但 Bringup 可由主循环执行，因此不能只因默认关闭而豁免。需要在保持输入快照、成组目标及 RC 抢占安全语义的前提下缩短范围，并补充专项验证；不能机械删除全部保护。
2. `USER_FILE/App/app_motorSHS.c:10,452` 仍 include HAL 并直接调用 `HAL_GetTick()`。这是基线已有依赖，不是协议/算法回归，但不符合本阶段 App 不直接 HAL 的边界。已有 `bsp_time.h` 可提供同一毫秒来源，后续最小修复无需重写 Motor。
3. `USER_FILE/App/app_ctrl.c:23` 注释仍写“待 Bsp FDCAN3 接入”，与已完成接入不符。仅需同步注释，正常 Wheel 调度必须继续关闭。此项本身不构成运行故障。

本轮选择保留代码并明确报告 FAIL，没有未经验证地调整 Wheel 并发行为，也没有为行数或接口风格继续重构。以上问题尚未解决，不应标记冻结完成。

## 实际模块关系和职责

```mermaid
graph TD
    ctrl[app_ctrl] --> legs[app_legs]
    ctrl --> motor[app_motorSHS]
    ctrl -. 正常任务未启用 .-> wheel[app_wheel]
    main[主循环 Bringup] --> wheel
    legs --> motor
    motor --> mw[mw_canSHS]
    wheel --> evo[app_motorQZB]
    evo --> mr[mw_canQZB]
    mw --> bsp[bsp_can]
    mr --> bsp
    bsp --> hw[FDCAN1 / FDCAN2 / FDCAN3]
    wheel -. 仅诊断 stats .-> bsp
    wheel -. phase .-> legs
```

| 模块 | 实际职责与审计结果 |
|---|---|
| app_ctrl | TIM6 调度 IMU、RC、Legs、Motor、日志；Wheel 常规任务保持注释 |
| app_legs | 四腿控制、映射及电机目标；依赖运动学/PID/VMC/gait、IMU；无 CAN 职责 |
| app_motorSHS | 生命周期、mode、目标、反馈轮询、offline/fault/watchdog/kill；正式反馈用 mwSHS_snapshot；遗留直接 HAL 时基见上 |
| mw_canSHS | ID/command/payload、节点缓存、反馈解析、heartbeat/encoder IDE 学习、未知双格式发送、一致 snapshot；无 App 安全策略或 HAL |
| app_wheel | mix、phase、ramp、方向、Velocity/Bringup 目标、整组故障退出，写 g_motorQZB；stats 仅展示；临界区问题见上 |
| app_motorQZB | OFFLINE/IDLE/CONFIG/WAIT_ENABLE/RUN/SWITCH/FAULT、kill epoch/rearm、超时、mode 事务、neutral/使能确认及发送失败策略 |
| mw_canQZB | 编码解码、state/parameter/broadcast、节点配置与缓存、独立 generation、semantic TX/RX/snapshot；不拥有 App phase 或 offline 策略 |
| bsp_can | 三路硬件初始化、bus、HAL 帧转换、FIFO/TX/RX callback、FD/BRS/TDC、bus-off、硬件 stats；无协议或 App 状态 |

正常跨模块依赖包括 Wheel 的 Legs phase 和公共 kill 输入；平台时间/临界区是平台依赖。Wheel 的 BSP stats 是明确诊断依赖，不参与 enable/mode/command 决策。无须新增 wrapper 或通用 Motor framework。

## 初始化、收发和并发

main 初始化 CubeMX FDCAN1/2/3，建立 MW 发送及 bus0/1 接收回调，再由 `bsp_can_init` 唯一启动三路硬件。task_init→app_wheel_init→app_motorQZB_init→mwQZB_init 初始化节点配置/cache，并登记 bus2 接收者；mwQZB_init 不再次启动硬件。

- Motor TX：App→MW 语义命令→帧类型选择→bsp_can_send→FDCAN1/2。未知节点保留 Standard+Extended 兼容发送；已学习节点使用相应格式。
- Motor RX：IRQ→BSP 通用 frame→mwSHS_recv→节点 cache→mwSHS_snapshot→App 生命周期。
- Motorevo TX：App→mwQZB_control/state/param→私有构帧→bsp_can_send(2)→FDCAN3。
- Motorevo RX：IRQ→BSP callback→mwQZB_recv→节点 cache→mwQZB_snapshot→App。feedback_id 独立于 node，不假设二者相等。

MW/MR snapshot 保存 PRIMASK、关中断、复制完整节点、恢复原中断状态；不裸读 ISR 多字段缓存。feedback generation 与参数 generation 独立；参数响应不更新在线时间，真实运动反馈时间供 App 判断 online。

状态命令构帧在临界区外完成；短临界区内读取实时 feedback generation 并执行非阻塞 BSP TX submit，成功才交付 baseline。HAL 路径为 FIFO 检查、Message RAM 写入及 TXBAR 提交，无 delay/等待；未扩大这一范围。ENABLE/DISABLE 后须有 baseline 之后 Component 接收的新反馈。这里定义的是 Component 接收顺序，不能额外保证电机采样时间或硬件 FIFO 中帧的原始到达时间。

其余短保护用于 cache/计数复制、generation 和共享状态更新。Wheel 的较长控制段是上述明确例外。TIM6 RC 写 g_wheel 控制输入，主循环 Bringup 读取，存在真实跨上下文访问；CAN ISR 只写 Component cache，不写 g_motorQZB。不能给所有 global 无差别加锁，也不能声称 Wheel 不需要任何同步。

## CONFIG 与安全

CONFIG 仅确认参数 11：首次请求建立参数 generation 提交边界→写 mode→等待新的 index=11、raw=请求值响应→neutral control→ENABLE→提交后的新反馈→RUN。每 20 ms 重试，首次请求起 500 ms 总 timeout；重试不重置总时限或基线。保留 MODE_MISMATCH/PARAM_TIMEOUT/TX fault。

无参数 24～35 启动读序列、范围比较、verified/ranges_verified 或专属 fault。通用参数 read/write/save 仍用于诊断配置。generation/index/value 防止缓存旧响应直接确认，但协议没有事务号，提交后才到达的同索引同值旧响应仍无法辨认；不以猜测延时掩盖限制。

保留上电不自动 RUN、offline 后 rearm、FAULT 需 enable low、kill epoch、模式切换先 disable 并确认、neutral-before-enable、RUN 丢 enabled→故障、motor error→故障、RX timeout→OFFLINE、TX failure→fault。运动反馈超时 200 ms；参数不续命。RUN 每次 App tick 都发送控制，不按目标是否变化抑制发送。

## 基线、协议和硬件对照

Dog→Legs 名称归一化后，App Legs 与 tag 一致。pid、leg_kin、vmc、gait、wheel_mix 去注释/空白后一致。Motor 除 snapshot 接口适配及命名注释外可执行内容一致。Wheel 控制函数在名称、临界区接口和旧 port 空门槛适配后计算表达式一致。未发现算法差异；未修改控制参数。

MW inline payload 编码与 tag 一致，ID/command 未更改。Motorevo quantize/dequantize、控制量化/位拼接和 feedback 赋值对照保持；固定 tag Codec 与当前 Component 测试覆盖 MIT、Servo、Velocity、state、feedback、parameter 和 broadcast。既有 Servo 文档歧义不处理。

Core FDCAN、TIM、IRQ 源和 .ioc 与 tag 原文一致。bus0/1/2 对应 FDCAN1/2/3；前两路 Classic 1 Mbps；第三路 FD/BRS、仲裁 1 Mbps、数据 5 Mbps、TDC offset/filter=12/0、64-byte element。Message RAM offset 为 0/1280/1600，原 FIFO/filter/IRQ 配置保留。Start/notification 在通用初始化中各路一次；bus-off 记录统计并按原机制清 INIT，不直接转换为 Motor fault。

静态 limits 只在初始化作必要有限数/范围/地址检查，动态命令继续检查 finite。正常启动不读取电机 Flash 范围；固件静态 range 必须通过上位机/调试流程人工核对。手册示例、placeholder、待实测标注仍有效，不能视为硬件配置已确认。

相对 sim-baseline 的累计批准差异：

1. Dog→Legs 命名；MW 协议/cache/IDE 学习及 snapshot 归 Component；三路 BSP 通用化。这些是结构迁移，不改变控制表达式。
2. Evo 使用物理 bus2，RX/TX/cache/Codec 归 Component，App 删除 raw mailbox/port，FD 专用壳退出。
3. ENABLE/DISABLE 的实时 generation+提交边界修复旧竞争窗口；参数 11 首次请求同样使用提交边界，避免提交前响应误确认。
4. 正常 CONFIG 删除 24～35 核验，启动少 12 个参数事务；不再因范围回读缺失/不匹配阻止启动，范围一致性由人工配置保证。参数 11 仍需确认。
5. 调试 API 去掉 range 验证状态；Bringup 使用通用硬件 stats，rx 为硬件取帧计数、rx_reject 为硬件拒绝，不将协议 unmatched 塞入 BSP；tx_drop 展示仍合并满队列与错误。

本阶段没有新增运行行为变化。

## 回归、构建与静态验收

执行 `test/run_tests.sh`，未改测试逻辑：

| 测试 | 场景 | 断言 | 失败 |
|---|---:|---:|---:|
| Motor | 17 | 3469 | 0 |
| MW | 5 | 47 | 0 |
| BSP/FDCAN3 | 5 | 237 | 0 |
| 算法组件 | 33 | 1010 | 0 |
| 原始 Codec | 6 | 27 | 0 |
| Motorevo Component（含 broadcast） | 6 | 3418 | 0 |
| Motorevo App | 31 | 1054 | 0 |
| 总计 | 103 | 9262 | 0 |

全新目录 `build/stage6-final`：CMake configure + Ninja/ARM GCC 14.2.1，60 步成功。生成 dog_test.elf，FLASH 79292 B、DTCMRAM 10856 B。符号检查包含 app_legs、MW/MR 接收、通用 BSP 和 MX_FDCAN1/2/3 初始化；无旧 FD 壳或 app_dog 链接。结果记录于 ignored 的 `build/stage6-test-results.txt` 与 `build/stage6-baseline-audit.json`。

生产源及 CMake 旧架构 grep 无残留：app_dog/g_dog/APP_DOG_/DOG_*、bsp_can_fd、旧 port、ranges_verified、bsp_can_snapshot、app_motorQZB_recv、泄漏到 App 的 make/pack/decode。BSP 无 MW/MR/App 协议职责；MR 公共头以 init/control/state/recv/snapshot/param 为核心。此项通过不代表上文 HAL/临界区问题不存在。

测试中旧 Codec 名在 test_mwQZB_codec_baseline.c/mwQZB_reference.c 合理存在，用于固定 tag 对照；STAGE4/STAGE5 为历史记录不清洗。test 当前 Git 已跟踪文件为 0，14 个已有源码/脚本/报告可作为未跟踪文件审阅；本轮新增本报告，未执行 git add。未发现其中有构建产物或临时日志。build/ 忽略规则实际屏蔽 ELF、测试输出和构建缓存，不需修改 .gitignore。既有 app_log.c 行尾空白不是本轮修改，保留。

## 实机与 Claude 对照清单

尚需实机验证：三路总线负载与 bus-off 恢复、Standard/Extended 实际节点兼容、FD/BRS/TDC、空载方向/反馈 ID/量程、mode/neutral/enable/disable 顺序、断线/kill/rearm/故障，以及修复 Wheel 临界区后的中断延迟。没有执行烧录或实机运行。

Claude 对照时使用同一 sim-baseline，并核对：

- Legs 顺序 LF/RF/LB/RB，hip/knee 索引 `{1,0},{3,2},{5,4},{7,6}`；两关节方向按腿 `+1,-1,+1,-1`，x_sign 全 +1。
- L1/L2=.210/.250 m，Lmin/Lmax=.136/.436 m，gear/torque ratio=8，折叠零位 hip=-.96761、knee=2.17241 rad；rotor turns/turns/s 经 2π/8 转 joint，关节 torque 经方向符号/8 写 rotor Nm target。
- FK/Jacobian、PID/VMC/gait、HOLD/STAND/TROT/PASSIVE、stance weight、重力前馈/姿态补偿/力矩限幅。默认 stand x/z=0/.28；VMC kp=600/1200、kd=20/30；ff_z=30；hold kp/kd=15/.3；tau_max=15；period/stride/height=.5/0/.05；姿态增益默认 0，dzmax=.04。完整宏仍以固件/tag 为准。
- Wheel direction `[-1,+1,-1,+1]` 待实测；vmax=10、kp=.5、ki=0、acc/dec=20/40、blend=.1；mix→phase→ramp→Velocity 顺序与 MIT Bringup origin/clamp。
- Evo pos±12.5、vel±10、kp 0..250、kd/ki 0..50、torque±50；这些配置不能推断为电机 Flash 已确认。Evo rad/rad/s/Nm 与 MW rotor turns/turns/s/Nm 不混用。
- TIM6 Legs/Motor 2 ms、RC 10 ms；Wheel 正常 tick 未调度，主循环 Bringup 2 ms；MR RUN 每次调用 tick 发控制。仿真不能假定正常 Wheel 链已经运行。

架构审计在此停止。测试通过是必要条件，未解决的冻结阻断不能被覆盖率或构建成功替代。
