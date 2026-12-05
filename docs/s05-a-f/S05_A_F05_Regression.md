# F05 最终回归

## 构建与位级比较

| 构建 | Flash B | DTCMRAM B | D2 B |
| --- | ---: | ---: | ---: |
| 起点 LEGACY Debug | 79,760 | 80,672 | 32 |
| 最终默认 / 显式 LEGACY Debug | 79,760 | 80,672 | 32 |
| 起点 NEXT Debug | 116,252 | 93,264 | 32 |
| 最终 NEXT Debug，核心 -O2 | 124,432 | 94,312 | 32 |
| NEXT Debug，核心 -Og | 126,232 | 94,312 | 32 |
| NEXT Debug，核心 -Os | 120,144 | 94,312 | 32 |
| NEXT MinSizeRel，核心 -O2 | 99,392 | 94,312 | 32 |
| NEXT Debug，RTT 关闭 | 117,748 | 24,056 | 32 |

NEXT Debug 相对起点增加 8,180 B Flash、1,048 B DTCM。生成的 OSQP trial 符号位于静态数据和 BSS，共 7,592 B。仍为单实例。NEXT Debug DTCM 使用率 71.95%。Flash load image 由 ARM objcopy 产生，默认/显式 LEGACY 与起点均通过 cmp。Flash SHA256 为 b0c712c81d352de0e3f837f465ff843f37e0e6eb257b8d3c00fafe36ca59f8d7，schema SHA256 为 f8f55e44a68426974bfa4054eb97dbbfc262c39890e134916c5fc9064364755d。

## 已运行测试

- 宿主 CTest 5/5。包括独立 QP 语料、原 Core、默认 App 闭锁、仅宿主授权反事实、起立/估计/适应和换相夹具。
- DWT、Wheel（双配置、双 RC 路径）、SHS 和 UART 全部通过。
- 修改后 Telemetry 全量 17/17，包含三个本地模拟 OpenOCD/TCP 用例。默认受限环境下的 14 个无需 TCP 监听的用例和基线全量结果也保留。
- dot 原 R02/R04、R03、R05/R06、R07 用当前生产 C 重编运行，原夹具及其断言未动。R02/R04 旧反例要求越界 DLS 仍接受，R03 要求旧的 34 拍直接站立仍产生八轴力矩，R05/R06 要求旧缓存可以升 Load，R07 授权反事实要求无效状态仍写使能。这些断言在当前代码处失败，详见 dot 日志。R07 默认参数锁无修改通过。
- R02 冻结夹具成功跑到 6,097 点运动学、左右映射、速度 PD。相同扩展构型扫描中 DLS 切换的髋/膝参考突变量分别缩小至约 0.00160/0.00370 rad。R03 狭窄摆动基准力矩反例，预检拒绝，候选基准约 1.494 N·m，高于夹具 0.15 N·m 限制。
- dot 原 NumPy/独立 KKT Python 分析没有在当前环境重跑。标准库回放独立重算 24 行约束、可用语料参考目标差和拒绝项，现有核心夹具独立重算倾斜下 wrench 和剩余。基线原 KKT 结果随包保存。R03 四组装配对照的 H、A、上下界、力基、wrench 映射和基础力矩保持一致。注入未置有效位的高度与速度后，新的层只装配 78.4532 N 的名义重力竖向项，水平速度项为零。对照见 r03-assembly-compare.txt。

## QP

全部 242 帧按工况热启动预算 160 和逐帧冷启预算 4,000，均接受 240 帧，拒绝一个不可行和一个非有限输入。逐帧冷启预算 160，b01_qp.npz 中交换帧 41、100 拒绝。接受的帧采用原标准，力约束最大误差 0.003 N、力矩误差 0.0005 N·m、带参考目标误差 0.001。迭代预算耗尽、矩阵和向量部分更新注入和下次完整恢复通过。生产迭代预算保持 160。

## 实时边界

实际调用链为 TIM6 → HAL → app_ctrl_tick → app_legs_tick → app_legs_next_step → ctrl_step。支撑拍至多一次 8×24 求解，起摆预检为有限次几何检查，起立和降落关节阶段无需 QP。App 在算前和提交前判断 1.3 ms 预算，超时禁止提交。该判断不等价于抢占求解器，也不包含同拍后续 SHS、遥测和中断序言/尾声。

ARM -O2 单函数报告中 app_legs_tick 1,216 B、app_legs_next_step 88 B、ctrl_step 160 B、ctrl_estimate 344 B、ctrl_gait 224 B、ctrl_support_capacity 256 B、ctrl_osqp_solve 264 B。把同时驻栈的已知帧组合后，未含 HAL、外部数学库等的保守观察达到约 2 KiB 量级。默认链接脚本保留 1 KiB 最小栈区，DTCM 仍有约 36 KiB 区间余量。链接成功不能替代实际栈高水位、嵌套和 2 ms 时限验证。实时性 AR-15 仅作静态审查。
