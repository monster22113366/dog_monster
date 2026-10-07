2026-10 起文件/符号已重命名，对照 .tmp_rename 映射（已归档至 [test/RENAME_MAP.md](RENAME_MAP.md)）；以下历史验证记录保持原语境。

# 阶段 5 验收

唯一行为基线：`sim-baseline^{commit} = f3057768519a2c6e1dff3899f6b0bbdca0dc5d4d`。
修改前完整重跑阶段 4：99 场景、10290 断言、0 失败，与批准结果一致。
本阶段未提交 Git，已有工作树修改保留。开始快照为本地 `build/stage5-pre-refactor.zip`。

## CONFIG

正常启动仅写参数 11 Control Mode，等待新的同索引且同值响应，随后发送中性控制目标、ENABLE，再等待 ENABLE 提交后的新运动反馈进入 RUN。切换模式仍先 DISABLE，并等待提交后的新 disabled 反馈。

删除了 24～35 的读取序列、expected_range/same_float、step、verified、ranges_verified 和仅用于范围比较的故障项。保留既有其余故障编号（编号 5 空置），避免日志编号重排。

参数 11 保留 pending_mode、param_wait、param_baseline、param_time、last_param。首次提交原子建立实时参数 generation 基线，每 20 ms 重试，首次请求起 500 ms 总超时；重试不重置基线或超时。新响应必须 generation 不同、index=11、raw=请求模式；值不匹配仍 MODE_MISMATCH，超时仍 PARAM_TIMEOUT，发送失败仍 TX fault。

协议没有事务号，无法辨认提交之后才到达的同索引同值旧响应，这一原有限制未扩大或以猜测延时替代。

静态量程数值未修改。原有限数、min<max、地址检查仍只在初始化执行，App 保留中性目标所需的零点/零增益检查。通用参数 read/write/save 均保留，诊断仍可访问范围参数。

## 平台与 Wheel

旧 Motorevo port 类型、对象、weak 函数及调用全部删除。App init 现在仅接收 config/count；新增短小 `bsp_time.h` 将已有 HAL_GetTick 包装为通用 bsp_millis，供 App 和 Component 共用，未更换时间源。App 临界区直接复用 bsp_critical。

CAN ISR 只更新 Component，不写 g_motorQZB。Bringup 与 App 状态机都在主循环；纯反馈展示不再需要旧 port 锁。但是 TIM6 的 app_rc 写 g_wheel，主循环 Bringup 与之共享控制输入，因此控制段原有保护改为 bsp_critical_enter/leave，未机械撤销。没有新锁框架，也没有扩大原控制段临界区。

Bringup 通过 bsp_can_stats(BSP_CAN_BUS3) 在短临界区复制硬件计数，仅作展示。tx_drop 保持 FIFO 满与 HAL 错误之和；rx 现在明确为硬件取帧总数，rx_reject 为硬件拒绝计数。删除 Bringup rx_unmatched 字段，协议接收统计仍可通过 mwQZB_rx_stats 诊断，不混进通用 BSP。

bsp_can_fd.c/.h 及 CMake、scheduler、测试引用完全删除。最终初始化：main 的 bsp_can_init 启动全部三路硬件；task_init→app_wheel_init→app_motorQZB_init→mwQZB_init 初始化节点并为使用的物理总线登记 mwQZB_recv。mwQZB_init 不启动硬件。RX：FDCAN3→通用 BSP bus2→mwQZB_recv；TX：App→Component→bsp_can_send(2)。

Start、ActivateNotification 仍只在通用 BSP 的三路初始化循环执行；FD3 的 TDC 12/0 路径保持，CubeMX、IRQ、ioc 未修改。

## 回归

命令：Git Bash 执行 `bash test/run_tests.sh`（Windows 将 `/usr/bin` 加入 PATH）。结果在 `build/stage5-test-results.txt`。

| 测试 | 场景 | 断言 | 失败 |
|---|---:|---:|---:|
| Motor | 17 | 3469 | 0 |
| MW | 5 | 47 | 0 |
| BSP/FDCAN3 | 5 | 237 | 0 |
| 算法组件 | 33 | 1010 | 0 |
| 原始基线 Codec | 6 | 27 | 0 |
| Motorevo Component / 广播 | 6 | 3418 | 0 |
| Motorevo App | 31 | 1054 | 0 |
| 合计 | 103 | 9262 | 0 |

App 断言减少主要来自每个场景不再重复执行 12 次范围事务。保留原有安全场景，旧范围不匹配测试改为旧参数 generation 不确认；新增提交前参数响应、参数 TX 失败、多次重试总超时、范围响应不影响启动。Component 增加接收者登记断言；BSP 继续覆盖完整硬件路径，旧 port 的三个断言改为实际平台时间/临界区检查。

全新目录构建：`cmake -S . -B build/stage5-final -G Ninja -DCMAKE_BUILD_TYPE=Debug`，随后 `cmake --build build/stage5-final --parallel 4`。60 步通过，生成 dog_test.elf；FLASH 79292 B，DTCMRAM 10856 B。

app_motorQZB.c：468→424 行；头文件：106→95 行。

## 静态与范围检查

生产源、构建引用及可执行测试中，旧 FD 壳、旧 port、ranges_verified、范围核验故障均无残留；阶段 4 历史验收文档保留原记录。App 没有 Codec/HAL/FDCAN 帧细节；通用 BSP 没有电机协议符号。

Wheel 各控制函数对照阶段 4，只存在临界区调用名及已删除 port 空指针门槛适配；混控、phase、ramp、Bringup 目标/位置原点/限幅和故障退出表达式不变。全部 Wheel/协议宏相同。Component 除成功初始化后的 callback 登记外逐字不变，提交边界修复未改。Motor、MW、Legs、app_ctrl/app_rc、通用 BSP、main 未改；Wheel 正常调度仍注释。

本阶段文件 diff 检查通过；全工作树既有 app_log.c:35 行尾空格仍保留，不属于本阶段修改。

相对 sim-baseline 的本阶段批准行为差异：不再因范围回读缺失/不匹配阻止启动，编码解码使用上位机人工核对的固件静态范围；CONFIG 只等待 Control Mode，启动因此减少 12 个参数事务。调试结构去掉核验状态，硬件统计展示口径如上。没有控制算法调优或协议歧义修正。

未进行硬件验证。量程是否与实机一致仍需上位机人工确认，保留原手册示例/待实测说明；未测实机 IRQ/总线负载与临界区延迟。阶段 5 到此停止。
