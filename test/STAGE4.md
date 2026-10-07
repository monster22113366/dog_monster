2026-10 起文件/符号已重命名，对照 .tmp_rename 映射（已归档至 [test/RENAME_MAP.md](RENAME_MAP.md)）；以下历史验证记录保持原语境。

# 阶段 4 验收记录

行为基线为 `sim-baseline^{commit}`：`f3057768519a2c6e1dff3899f6b0bbdca0dc5d4d`。
这是 annotated tag；tag 对象 hash 与 commit hash 不同。当前 HEAD 仍是上述 commit，阶段 2～4 修改未提交。

## 通信职责

- `mwQZB_init(config, count, millis)` 复制最多 8 个节点的 bus、node、feedback_id、format、limits。初始化检查固定量程、地址冲突和硬件总线配置。
- `mwQZB_control`、`mwQZB_state`、`mwQZB_param_read/write/save` 直接构造通用硬件帧并调用 `bsp_can_send`。返回 1 成功、0 FIFO 满、-1 参数/HAL 错误；control 另用 -2 区分非法动态命令，保留 App 的 BAD_COMMAND 与 TX 故障语义。
- `mwQZB_recv` 由通用 BSP 的 bus 2 callback 直接调用，按配置反馈 ID 路由，支持 feedback_id 与 node 不同及 feedback_id=0。
- `mwQZB_node_t` 保存 feedback、feedback_count、last_feedback_time、have_feedback、last_param、param_count。last_param 同时提供 raw 与 Float32 位解释 value，App 不再做位转换。
- 只有运动反馈更新时间和 feedback_count；参数响应只更新 last_param/param_count。App 仍使用原 200 ms 在线门槛。
- `mwQZB_snapshot` 用现有 `bsp_critical.h` 保存/恢复 PRIMASK，仅在临界区复制节点状态。
- `mwQZB_command_valid` 供不发送目标的 App 阶段做输入安全检查。实际 RUN 路径由 `mwQZB_control` 检查一次并编码一次；静态量程不随 tick 重验。
- 64 字节广播保留为次要 `mwQZB_broadcast_control/state` 接口。控制广播使用全部 8 个已配置节点的量程，不接入 App。

## 单独说明：ENABLE/DISABLE generation 竞争修复

首次 ENABLE/DISABLE 调用 `mwQZB_state(..., &baseline)`。构帧在临界区外，Component 在短 PRIMASK 临界区读取实时 feedback_count 并提交 8 字节帧；成功才输出 baseline。重试不重置首次命令基线。参数首次请求同样返回 param_count 基线。

已阅读本工程 `HAL_FDCAN_AddMessageToTxFifoQ` 与 `FDCAN_CopyMessageToRAM`：发送路径检查 FIFO、写入头和 8 字节数据、写 TXBAR，无阻塞等待、超时轮询或中断依赖。快照临界区没有调用 TX；状态提交临界区没有浮点编码或 App 状态机。

新反馈的定义是命令成功入队之后由 `mwQZB_recv` 接收的反馈。该定义不等价于电机采样时间，也无法判断在硬件 RX FIFO 中已排队、但尚未由 ISR 投递的帧的采样先后；没有新增协议 transaction ID 或猜测时间窗口。

测试在真实 critical header 的主机 CMSIS 替身中注入“关中断之前的 RX”，验证命令前反馈纳入 baseline、命令后反馈才可确认、提交期间 PRIMASK 被屏蔽、失败不输出新 baseline。App 测试分别验证 ENABLE/DISABLE 的旧反馈竞争、失败、neutral-before-enable、RUN 每拍发送和完整 Velocity→MIT→Velocity 切换。

## 本阶段保留内容

App 删除 raw mailbox、CAN RX 入口、ID 判断、make/pack/decode 调用与 TX callback。保留参数 24～35 的 12 步核验，以及参数 11 写入/新响应确认、索引匹配、baseline、20 ms 重试、500 ms timeout、ranges_verified。

`bsp_can_fd` 暂未删除：Wheel 仍使用 `bsp_can_motorevo_port()` 的 millis/enter/leave 和 `bsp_can_fd_stats()`；scheduler 仍通过其中的一行注册函数登记 `mwQZB_recv`。它不再转换或发送 CAN 帧，不调用 App RX。接收协议统计来自 Component，硬件统计来自通用 BSP；没有将 BSP stats 放进 App。

## 验证结果

运行入口：`bash test/run_tests.sh`（Windows 使用 Git Bash，并将 `/usr/bin` 放入 PATH）。

| 测试 | 场景 | 通过断言 | 失败 |
|---|---:|---:|---:|
| 算法组件 | 33 | 1010 | 0 |
| Motor | 17 | 3469 | 0 |
| MW | 5 | 47 | 0 |
| BSP / FDCAN3 Component 集成 | 5 | 237 | 0 |
| 原始 sim-baseline Codec 向量 | 6 | 27 | 0 |
| Motorevo Component 差分/缓存/提交边界 | 5 | 3328 | 0 |
| Motorevo 广播 | 1 | 88 | 0 |
| Motorevo App 安全状态机 | 27 | 2084 | 0 |
| 合计 | 99 | 10290 | 0 |

原 BSP/FD 的 5 场景/220 断言迁为真实 Component 集成测试，覆盖原硬件转换、FIFO/HAL 错误、bus-off、MW 路径及 FDCAN3 TX/RX/诊断，不再测试已删除的 App RX 和 port.tx 接口。

协议差分每次从固定基线 commit 只读提取 Codec：三种控制模式共 243 组输入、256 组反馈、全部合法参数索引的 read/write，以及 save。额外固定向量验证状态命令。量化/反量化函数体、34 条控制编码赋值、8 条反馈解析赋值也做过源码对照，表达式不变。

固件使用全新目录构建：

```text
cmake -S . -B build/stage4-final -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build/stage4-final --parallel 4
```

61 个构建步骤成功，生成 `build/stage4-final/dog_test.elf`。FLASH 79956 B，DTCMRAM 10912 B。

阶段 4 前文件备份在 `build/stage4-pre-refactor.zip`；测试输出在 `build/stage4-test-results.txt`。二者是本地构建证据，不是行为基线。

## 差异与限制

- 本阶段生产变更仅涉及 mw_canQZB.c/.h、app_motorQZB.c/.h、bsp_can_fd.c/.h。
- Wheel、Legs、Motor、MW、通用 BSP、调度文件相对阶段 4 开始逐字节未变。FDCAN 配置、IRQ、ioc 与 sim-baseline 相同。Wheel 正常 tick 仍未进入正式调度。
- 相对 sim-baseline，明确的安全行为修复是拒绝用命令提交前已投递的反馈确认 ENABLE/DISABLE；这是用户批准的并发修复。新增初始化拒绝非法 bus 或将 FD 配到 Classic 总线，属于固定硬件配置边界检查。有效配置下未改控制算法、量程、协议布局、CONFIG 顺序或故障恢复要求。
- App、Component 公共头文件及通用 BSP 的禁止符号检查通过。历史 Codec 测试/参考桥保留旧函数名称，用于直接运行基线，不是生产调用者。
- 本阶段改动文件 `git diff --check` 通过。全工作树仍有阶段 2 已报告的 app_log.c:35 行尾空格，本阶段未处理。
- Servo、Velocity、反馈布局的既有文档歧义保留在 Codec 注释中，未借重构修正。
- 未进行硬件验证；未测量实机 RX ISR 浮点解析耗时、临界区最坏延迟及 CAN 负载。host 测试与固件编译不能替代实机时序验证。

阶段 4 到此停止，尚未删除 range verification、简化 CONFIG 或清理 Wheel 平台 port。
