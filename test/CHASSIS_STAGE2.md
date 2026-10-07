2026-10 起文件/符号已重命名，对照 .tmp_rename 映射（已归档至 [test/RENAME_MAP.md](RENAME_MAP.md)）；以下历史验证记录保持原语境。

# 阶段二交付说明

完成轮底盘 app_chassis、ET07 遥控映射和站立高度调节。工程根目录经 Get-Location 确认为 `D:/ELECT/dog_monster/dog_test`。基于任务开始时已有的阶段一工作区增量修改，未提交 Git、未切换分支、未烧录或操作硬件。

轮控默认不接管（enable=0），请求默认 HOLD；接管后每 2 ms 执行，主循环 app_motorQZB 保持原调度。默认最高轮速 7 rad/s，MIT 速度模式实现驱动和零速阻尼保持。小跑默认强制 HOLD。遥控 SC 控 OFF/HOLD/DRIVE，右摇杆控轮速与转向；CH3 在 STAND 调高度，在 TROT 回中武装后调步长。

文件统计相对**本次开始时的工作区快照**，不是 Git HEAD；新增/删除行按文本差异统计，不计换行符转换和 build 产物。受禁改约束的 BSP、协议层、轮组件现有函数及电机 App 均未修改。

| 文件 | 操作 | 新增行 | 删除行 | 当前行数 |
|---|---|---:|---:|---:|
| `CMakeLists.txt` | 修改 | 1 | 0 | 102 |
| `USER_FILE/App/app_chassis.c` | 新增 | 132 | 0 | 132 |
| `USER_FILE/App/app_chassis.h` | 新增 | 53 | 0 | 53 |
| `USER_FILE/App/app_rc.c` | 修改 | 73 | 15 | 279 |
| `USER_FILE/App/app_rc.h` | 修改 | 9 | 9 | 102 |
| `USER_FILE/App/app_legs.c` | 修改 | 13 | 2 | 478 |
| `USER_FILE/App/app_legs.h` | 修改 | 12 | 1 | 90 |
| `USER_FILE/App/app_ctrl.c` | 修改 | 3 | 0 | 112 |
| `USER_FILE/App/app_ctrl.h` | 修改 | 2 | 2 | 43 |
| `USER_FILE/App/app_log.c` | 修改 | 3 | 1 | 157 |
| `USER_FILE/Componnet/gait/gait.c` | 修改 | 9 | 0 | 51 |
| `USER_FILE/Componnet/gait/gait.h` | 修改 | 3 | 0 | 33 |
| `test/run_tests.sh` | 修改 | 29 | 0 | 104 |
| `test/test_components.c` | 修改 | 21 | 1 | 673 |
| `test/test_app_chassis.c` | 新增 | 174 | 0 | 174 |
| `test/test_app_rc.c` | 新增 | 152 | 0 | 152 |
| `test/test_app_legs_height.c` | 新增 | 49 | 0 | 49 |
| `test/CHASSIS_STAGE2.md` | 新增 | 89 | 0 | 89 |
| `CHASSIS_TASK.md` | 删除 | 0 | 82 | 0 |

验证命令：

```sh
bash "test/run_tests.sh"
cmake -S "." -B "build" -G Ninja
cmake --build "build" --parallel 4
```

全部 14 组主机测试通过，原有测试及其编译选项保留，没有删减断言。新增轮控和腿高接线测试额外启用 `-Wpedantic`，全部主机测试使用 `-Wall -Wextra -Werror`。

| 测试 | 最终结果 |
|---|---|
| components | 34 场景，2220 PASS，0 FAIL |
| app_motorSHS / mw_canSHS / bsp_can | 3469 / 47 / 234 PASS，均 0 FAIL |
| 独立 Motorevo 编解码参考 | 12 用例，0 FAIL |
| Motorevo 协议 4 种 FD/BRS 组合 | 各 106 PASS，0 FAIL |
| app_motorQZB | 28 场景，3718 PASS，0 FAIL |
| app_chassis，TROT_DRIVE=0 / 1 | 1848 / 3048 PASS，均 0 FAIL |
| app_rc（真实 SBUS 解码与 App） | 187 PASS，0 FAIL |
| app_legs_height（真实腿任务） | 2247 PASS，0 FAIL |

| 任务书要求 | 对应用例与覆盖 |
|---|---|
| 1：关闭轮控不写驱动 | test_app_chassis::test_disabled：不同模式/非法输入、多拍、四轮输入保持、反馈掩码与日志刷新 |
| 2：OFF 清零 | test_motion：DRIVE→OFF→DRIVE 从零起步 |
| 3：HOLD 阻尼 | test_motion：保持使能、速度模式、HOLD_KD、按 DEC 收敛到零 |
| 4～6：方向、混控、斜坡 | test_motion：正反向四轮、左右转向、同比例压缩、逐拍 ACC/DEC 约束、反向经过零 |
| 7：输入防护 | test_motion：vmax 超限/负/NaN/Inf、fwd/yaw NaN，最终零目标且不产生 NaN，不改写输入 |
| 8：腿模式约束 | test_legs_and_fault：PASSIVE→OFF；宏 0→HOLD；宏 1 下 0.25 摆动与 0.75 支撑相 |
| 9：故障与首次上线 | test_legs_and_fault：FAULT/OFFLINE 锁存、请求保持、观察 OFF 后恢复、故障持续不能恢复、逐轮首次上线等待 |
| 10：观测输出 | test_disabled / test_legs_and_fault：反馈方向、online/running 位、日志影子、临界区屏蔽状态恢复 |
| 11～12：SC 与轮摇杆 | test_app_rc::test_switch_and_axes：三挡、抖动、旧帧不累计、稳定发布、死区、正反方向、非 DRIVE 零命令；test_loss_sync_kill：上线/重连/使能同步不发布 |
| 13：站高映射 | test_leg_mapping：两端、中点、单调、11 位通道越界到满量程范围外仍限幅；NaN/Inf stand_z 在腿接线测试中验证 |
| 14：小跑步长 | test_leg_mapping：死区、正负对称、限幅、极端位置入 TROT、回中武装、再次进入重新武装；test_switch_and_axes：发布 TROT 前清旧步长 |
| 15：离线/急停 | test_loss_sync_kill：超时、failsafe、首帧后立即 failsafe、一次性 HOLD/收步/TROT→STAND、SD 触发与释放、保留非遥控急停所有权；附带原 SA 零位和 SB 重试回归 |
| 16：纯函数 | test_components::test_gait_slew：步进限速、无过冲、上下限、NaN/Inf、无效步长 |
| 17：腿高接线 | test_app_legs_height：真实 app_legs.c，STAND 限速/限幅、目标输入不改写、PASSIVE/HOLD/TROT 冻结、步态名义高度、TROT→STAND 原渐变后继续追目标 |

CMake 重新配置成功，固件完整首轮编译与最终增量编译均无编译告警，链接成功。最终 `build/dog_test.elf`：**2,217,936 字节**，修改时间 **2026-10-06T18:32:24+08:00（北京时间）**。链接报告 FLASH 77,084 B / 1 MB，DTCMRAM 9,600 B / 128 KB。

实现选择与边界：

- §2 采用独立 SC candidate/stable_frames，复用原 SB 策略，无额外通用框架。仅已稳定发布 DRIVE 才放行轮摇杆；重连后必须重新稳定拨档。关闭遥控不改 chassis.enable，符合手动台架所有权要求。
- 小跑武装同时在“发布 TROT 请求前”和“观察到实际腿模式变化时”复位，防止遥控 10 ms 与腿控制 2 ms 的采样间隙沿用旧步长；重连/重新使能也重新武装。SB 门控与重试、SD 急停路径保留。
- 沿用 loss_handled 一次性机制，并修复“首个同步帧后立即 failsafe”遗漏失联处理的边界；这是满足失联要求的最小补充，已有回归用例。
- §4 使用现有 gait 组件新增纯函数 gait_slew，不改变已有函数。几何断言按 |stand_x|≤0.05 m、Z_MAX=0.38 m 检查，名义腿长约 0.3833 m，并要求至少 0.01 m 余量；没有新增 stand_x 运行时限幅。
- z_cur 仅 STAND（包括入口渐变期间）按 0.05 m/s 推进，其他模式冻结；返回 STAND 从冻结值向限幅后的最新 stand_z 慢速靠拢。原 1.5 s 入口渐变保留，限速针对名义高度，不替代入口足端轨迹或姿态修正。
- 首次全部轮在线之前只等待，不锁存；全部在线后检测 FAULT/OFFLINE。故障仍存在时可记住 OFF 确认，但必须故障消失、全部在线并收到 HOLD/DRIVE 才恢复。非法 mode_req 按 OFF 处理。
- 非法轮速输入得到零混控目标后仍经过 DEC 斜坡，不把运动中速度瞬间截断。HOLD 和默认小跑 HOLD 同样按 DEC 收零。
- SBUS 通道是 uint16_t/11 位整数，不存在 NaN 遥控原始值；NaN/Inf 防护在浮点 stand_z 和轮控输入入口测试。浮点宏静态断言使用 GCC 的 `__extension__ _Static_assert`，与现有 ARM GCC/主机 GCC 工具链一致。
- 全仓库（含隐藏文件）搜索确认旧通道宏已无源码、测试或记录器引用；仅用户已有 `.tmp_chassis_prompt.txt` 的任务原文仍提到旧名称，该文件不在本次允许修改范围，保留原样。
- KISS/YAGNI：新增一个轮控 App，状态与日志保持局部，无动态内存、无等待。DRY/SRP：复用 wheel_mix/wheel_ramp/wheel_phase_scale，将站高限速留在无硬件依赖的纯函数中；调度和记录器只做注册。

未覆盖与待仿真确认：

- app_legs 站高接线已实际主机运行覆盖；反馈为固定桩、姿态修正关闭，不证明负载下力矩、稳定性、足地接触或实际高度响应。未运行 MATLAB 仿真。
- TIM6 实际执行耗时、CAN 总线并发时序、真实电机故障恢复及记录缓冲区写入未做硬件验证；主机检查了记录描述符及影子量。新增 chassis 与第六个任务统计使记录帧布局变化，解析时应按本次 ELF 描述符读取。
- 方向符号仍为任务指定占位值 -/+/-/+，装机后需确认；24.5 V 默认 7 rad/s，改用 48 V 电池后再评估 VMAX。保持为零速阻尼，受外力时仍可蠕动。
- 禁改文件 app_motorQZB.h 中阶段一“电压原因待确认”的历史注释按约束保留；本次已在 app_chassis.h 写入确认后的电压依据。除上述明确边界补充外，无功能范围偏离。根目录 CHASSIS_TASK.md 已按要求删除。

## 默认值更新（stand_x/ff_z）

- `USER_FILE/App/app_legs.c` `app_legs_init()`：`stand_x` 默认改为 `-0.02f`，依据仿真降低姿态与后膝峰值，质心待实测确认；`ff_z` 默认改为 `32.6f`，按加轮整机约 13.3 kg 估算，称重后修正。
- `USER_FILE/App/app_legs.h`：同步结构体字段和使用说明中的默认值与依据。
- `test/run_tests.sh`：全部测试通过；CMake 固件构建无告警并链接成功。

## 台架宏 APP_CHASSIS_IGNORE_LEGS

- 默认 0；置 1 仅绕过“腿 PASSIVE → 底盘强制 OFF”，仅限腿未装、轮子悬空的台架。首次四轮在线门控、FAULT/OFFLINE 锁存与 OFF 一拍确认、非法请求保护、TROT_DRIVE=0 的 HOLD 策略均保留。上整机前必须改回 0。遥控默认关闭，使用时先使能 `g_rc.enable`（已核对 app_rc.h）。
- 实现仅用 `#if` 包围原 PASSIVE 条件，遵循 KISS/YAGNI，不增加状态或重构；测试复用原 setup/check_off，遵循 DRY。头文件宏为 1 时输出指定中文 `#warning`。
- 修改前原 14 组测试全部通过；修改后 `bash test/run_tests.sh` 的 16 组全部通过。轮控 `(IGNORE_LEGS,TROT_DRIVE)` 为 `(0,0)/(0,1)/(1,0)/(1,1)` 时分别为 4318/6718/4326/6726 PASS，均 0 FAIL；其他原测试结果不变。默认变体保留全部原断言与严格告警选项；台架变体因 C11 的 #warning 扩展不启用 Wpedantic，并仅对 cpp 告警取消 Werror，保留可见警告。
- 要求→用例：`test_bench_interlocks` 覆盖 (a) PASSIVE+DRIVE 的四轮 enable/mode/vel/vel_kd 与 -/+/-/+ 符号；(b) PASSIVE+HOLD 零速阻尼；(c) 分别缺任一轮仍 OFF；(d) FAULT/OFFLINE 锁存、恢复前须 OFF 一拍、故障持续不恢复；(e) 穷举 3～255 非法请求；(f) TROT+DRIVE 在 TROT_DRIVE=0 时 HOLD，并检查驱动输出。`test_legs_and_fault` 原有回归保留，宏为 1 时仅替换 PASSIVE 预期。
- 默认行为核对：以修改前记录的预处理 SHA256 校验原条件基线；默认配置与显式宏 0 的预处理结果除空白外完全一致。使用固件实际 ARM 编译参数并关闭调试信息，比对修改前后 app_chassis.c 的汇编，结果逐字节一致（SHA256 `cf7e574099c4eed61c8846d0b672904629672e40f761e5d64cbe5e43b1fa2eb9`）。
- 默认固件：`cmake -S . -B build -G Ninja` 后完整 `--clean-first --parallel 4` 重编译，60 步无告警、链接成功。最终 `build/dog_test.elf` 为默认宏 0，大小 **2,217,960 字节**，修改时间 **2026-10-06T21:35:23+08:00**，SHA256 `0777b308a6d17a3846eca6e70442f26eb1c021fc39f0cdf63a63a99b4a592c11`。
- 台架固件：独立 `build_bench_tmp` 使用 `-DCMAKE_C_FLAGS=-DAPP_CHASSIS_IGNORE_LEGS=1` 配置，60 步编译与链接成功，出现指定中文警告及 GCC 的 C11 #warning 扩展告警；未覆盖默认 ELF。
- 路径选择：先 pwd 得到 `D:/ELECT/dog_monster/dog_test`；指定 `C:/Users/34903/dog_test` 不存在，选择在当前已有工程完成。未提交、未调用 openocd、未烧录或操作硬件。编译警告不等于禁止生成台架固件，整机使用前仍须恢复宏 0。
- 清理受阻：自动审批策略以 “blocked by policy” 拒绝删除 `build_bench_tmp` 和 `.tmp_bench_macro_prompt.txt`，未提供具体原因；这两项仍留在工程中，需后续清理。

## enable 1→0 释放

- 缺陷：接管后关闭 enable 原先直接返回，四轮仍保留上次的 enable=1。修复在实际发布驱动输入后置 s_owned，初始化清零；关闭首拍在现有临界区内仅清四轮 enable，并清 s_speed/target/s_owned。后续关闭拍及从未接管时完全不写电机对象，只刷新原有输出；不改变 s_ready/s_latched/s_off_seen。使用一个局部状态复用现有发布与临界区，遵循 KISS/DRY/YAGNI，不新增接口。
- 变更位置：app_chassis.c 第 28、54、111～119、151 行；app_chassis.h 第 6～7 行仅更新使用说明；test_app_chassis.c 第 45 行先验证释放后保留全部原断言，第 73～184 行补充回归及 main 注册。本节仅追加，不改历史说明。
- 要求→用例：(a)(b)(d)(f) test_enable_release 覆盖 DRIVE/HOLD 且电机 RUN 时关闭、仅 enable 字节变化（包括 mode/vel/vel_kd/tq/pos 等现场逐字节保持）、多拍后手动使能和速度不被覆盖、target 与日志归零、重新接管首拍不超过 ACC·dt、后续达到正常轮速和再次释放；(c) test_never_owned 覆盖默认始终关闭及置 1 但尚未 tick 两种未接管状态，逐字节验证四轮对象不变；(e) test_release_fault_latch 覆盖关闭不解除锁存、关闭时 OFF 不算确认、既有 OFF 确认保留、s_ready 保留；test_disabled 原反馈和日志检查保留。
- 四组合 (IGNORE_LEGS,TROT_DRIVE)=(0,0)/(0,1)/(1,0)/(1,1) 分别 16062/18462/16070/18470 PASS，全部 0 FAIL。原版 bash "test/run_tests.sh" 的四组合通过，但随后 app_rc 因已有默认 APP_CHASSIS_IGNORE_LEGS=1 的 #warning 被 -Werror 阻断。未修改脚本、宏或告警选项；用下列进程内 gcc 包装仅给未显式指定腿宏的编译补充宏 0，完整 16 组通过，四组合参数不变：

```sh
gcc() { case " $* " in *-DAPP_CHASSIS_IGNORE_LEGS=*) command gcc "$@" ;; *) command gcc -DAPP_CHASSIS_IGNORE_LEGS=0 "$@" ;; esac; }
source "test/run_tests.sh"
```

- 固件按当前源码默认宏（IGNORE_LEGS=1、TROT_DRIVE=0）执行 cmake -S "." -B "build" -G Ninja 及 cmake --build "build" --parallel 4，60 步完成并链接成功。已有 #warning 及对应 C11 扩展告警仍可见，无其他告警；受头文件仅注释约束，不修改默认宏或屏蔽告警，因此未满足“默认构建无告警”和“原版测试脚本全部通过”。build/dog_test.elf 大小 2,218,228 字节，修改时间 2026-10-06T22:11:27+08:00；FLASH 77,164 B，DTCMRAM 9,600 B。原始测试、补充测试和构建日志分别在 build/release_tests.log、build/release_tests_explicit.log、build/release_build.log。
- 路径选择：pwd 为 D:/ELECT/dog_monster/dog_test，指定 C:/Users/34903/dog_test 不存在，直接在 D 盘现有工程完成。仅修改指定四个文件（另有 build 构建产物和日志）；按要求清理 .tmp_release_prompt.txt，未创建临时目录，未提交、烧录、调用 openocd 或操作硬件。风险边界：主机测试验证软件命令，不证明实机失能时延；实际电机失能由后续电机状态机处理。当前默认仍是已有台架宏 1。

## g_rc.enable 释放与遥控监视模式

- 缺陷与修复：RC 接管后关闭使能曾保留底盘 enable 和末次 DRIVE 输入。app_rc.c 增加 chassis_owned（第 34 行），随 enable=1 置位；关闭沿仅在拥有底盘时将 fwd/yaw 清零、mode_req 恢复 HOLD、enable 清零并释放所有权（第 186～197 行）。后续监视拍及从未接管时保留手动台架输入。复用底盘原有四轮释放逻辑，不改失联分支或腿行为；一个局部标志满足 KISS/YAGNI，不新增接口或重复轮控逻辑。
- 要求→用例：test_enable_release（第 152 行）覆盖 (a) DRIVE 非零双轴关闭即释放、(b) 后续不同帧保留手动值、(e) 重新使能 SC 同档只同步、拨动后才发布及再次释放；test_monitor_only（第 214 行）覆盖 (c) 从未接管及未采样的使能切换、(d) SB/SC 三档、全部通道低/中/高、SD 按下松开、SA 双向保持超过阈值、frame_lost/failsafe/超时，逐拍检查所有控制哨兵和急停桩零调用，并检查通道、开关、帧数、在线及统计；test_release_after_loss（第 258 行）覆盖 (f) 超时/failsafe 后关闭仍释放。监视矩阵另覆盖急停初值 0/1 和腿 PASSIVE/STAND/TROT。
- 结果：bash test/run_tests.sh 全部 16 组通过。RC 23358 PASS、0 FAIL，原用例单独运行 187 PASS、0 FAIL，未削弱原断言。底盘 (IGNORE_LEGS,TROT_DRIVE)=(0,0)/(0,1)/(1,0)/(1,1) 分别 16062/18462/16070/18470 PASS，均 0 FAIL。仅 RC 编译显式加 -DAPP_CHASSIS_IGNORE_LEGS=0（run_tests.sh 第 95 行），解决默认台架 #warning 与 -Werror 冲突，四组合照旧。
- 文档：app_rc.h 第 5 行补充监视验收变量、关闭沿释放例外及停车步骤；app_chassis.h 第 18 行仅同步注释，默认 APP_CHASSIS_IGNORE_LEGS=1 不变。
- 固件：cmake -S "." -B "build" -G Ninja 和 cmake --build "build" --parallel 4 成功；build/dog_test.elf 为 2218328 字节，修改时间 2026-10-06T22:32:48+08:00。出现预期 IGNORE_LEGS=1 台架警告及 #warning 的 C 标准扩展警告，无其他告警。FLASH 77204 B、DTCMRAM 9600 B。日志为 build/rc_release_tests.log、build/rc_release_configure.log、build/rc_release_build.log。
- 选择与边界：先 pwd 确认当前为 D:/ELECT/dog_monster/dog_test，指定 C:/Users/34903/dog_test 不存在，选择当前实际工程完成。只改指定六个文件，产物均在 build/ 内；按要求删除 .tmp_rc_release_prompt.txt，不提交、不烧录、不调用 openocd、不操作硬件。RC 使能期间的小跑步长在关闭使能后保持最后值，属于已有行为，建议另行评估；本次不处理 g_legs.stride/cmd。主机测试不验证实机释放时延，四轮释放仍由后续底盘任务执行。

## 左摇杆绝对式步长

- 缺陷：原小跑映射以中位为零、允许负步长且要求回中武装，不适合 CH3 不回中的油门式摇杆。现在用无死区归一化，norm≤-0.9 时输出 0 并武装，否则武装后输出 (norm+1)/2×MAX；后/中/前为 0/0.03/0.06 m。进入 TROT 必须先拉到底；stride_armed 的全部清零条件原样保留。STAND 绝对站高、右摇杆死区、失联、急停、校准、SC 和底盘释放逻辑均不改。局部映射修改并复用原状态与测试帧桩，遵循 KISS/DRY/YAGNI，不新增控制职责。
- 要求→用例：(a)(b)(e)(f) test_leg_mapping 覆盖后/中/前三点、0～2047 全部输入的单调和限幅、阈值附近 417～423（420 输出零，421 输出小正值），以及 STAND 不写 stride、TROT 不写 stand_z；(c)(d)(g) test_stride_rearm 覆盖 SB 在中位/前端进入 TROT 后逐拍零输出、拉到底再回中、TROT→STAND→TROT、重新使能、超时/failsafe 恢复重新武装及失联收步/请求 STAND。原 test_loss_sync_kill、test_monitor_only、test_enable_release、test_release_after_loss 和右摇杆/SC 回归保留。
- 结果：bash "test/run_tests.sh" 全部 16 组通过，RC 33649 PASS、0 FAIL；底盘 (IGNORE_LEGS,TROT_DRIVE)=(0,0)/(0,1)/(1,0)/(1,1) 分别 16062/18462/16070/18470 PASS，全部 0 FAIL；腿高接线 2247 PASS。脚本已有 RC 专用 -DAPP_CHASSIS_IGNORE_LEGS=0，沿用且无需修改；头文件台架宏默认 1 保持不变。
- 编译：cmake -S "." -B "build" -G Ninja 与 cmake --build "build" --parallel 4 成功，60 步完成；预期台架 #warning 及 C 扩展警告保留。build/dog_test.elf 为 2218444 字节，修改时间 2026-10-07T10:55:17+08:00；FLASH 77228 B、DTCMRAM 9600 B。测试/配置/构建日志位于 build/stride_abs_{tests,configure,build}.log。
- 选择与风险：pwd 为 D:/ELECT/dog_monster/dog_test，指定 C:/Users/34903/dog_test 不存在，选择当前实际工程；仅修改 app_rc.c、app_rc.h、test_app_rc.c 和追加本节，构建产物均在 build/ 内。按要求删除 .tmp_stride_abs_prompt.txt，未提交、烧录、调用 openocd 或操作硬件。不再支持负步长，即小跑不能倒退；零区上缘按指定公式跳到约 5% MAX。MAX 保持 0.06，首次实机建议下调，0.04 的仿真结论来自用户，本次未做仿真或实机验证。


## 丢帧失联/上电清错/旋钮复位手势

- 背景：RF207S 在发射机关闭后仍持续发送旧通道帧，age_ms 很小但 lost 连续置位，failsafe 延迟约 0.7～1 s；轮电机 CAN 超时 0x2000 可锁存，MCU 复位不能清除。
- 实现：app_rc.c 新增 last_good_ms/good_valid，仅新解码且非 lost/failsafe 的帧刷新，good_age_ms 使用无符号差；超过 APP_RC_LOST_MS=100 ms 离线，原一次性失联动作与重连只同步保留。app_motorQZB_init 挂起四轮一次清错，公开 request_clear 在短临界区内置位，复用原在线且 enable=0、反馈失能后发送 0xFB 的一次性机制。
- 手势：CH6（下标 5），最左≤400→最右≥1660→最左→最右；第一次到最右至第二次到最右≤3000 ms，S1 中间游走不限时。复位请求腿 PASSIVE/stride=0、轮 OFF/fwd=yaw=0，并挂起四轮清错；SB/SC 同步共用 sync_switches，须再拨动才重新发布。监视模式仅检测计数，控制量及 clear_error 哨兵不变。复位触发拍跳过常规命令处理，避免覆盖复位结果，不改急停所有权、零位或故障字段。职责分为手势检测、复位动作和同步，复用现有电机清错与底盘释放机制，遵循 KISS/DRY/SRP/YAGNI。

| 要求 | 用例 | 结果 |
| --- | --- | --- |
| A：短暂/间歇丢帧、连续丢帧、重连、failsafe、从未好帧、回绕 | test_good_frame_loss：90 ms 不离线、好帧刷新、100 ms 仍在线/110 ms 离线、旧帧 age=0、只处理一次、重连只同步、UINT32_MAX | 通过 |
| A/C：监视模式零写入 | test_monitor_only/check_monitor：既有矩阵增加四轮 clear_error 哨兵，完整手势 reset_count=1，连续 lost 仍刷新 good_age/online；急停原值 0/1 | 通过 |
| B(a)(b)：首次在线失能仅清一次、离线挂起 | boot_clear：四轮逐帧检查 0x101～0x104 和 FF FF FF FF FF FF FF FB，重复 tick 不重发 | 通过 |
| B(c)：上电反馈 0x2000 | boot_fault_clear：FAULT(MOTOR)、一次清错、故障反馈消失后 IDLE | 通过 |
| B(d)(e)：遥控再次请求、手动清错回归 | requested_clear：临界区恢复、RUN 不发、停机反馈失能才发；clear_once 保留原断言，仅把累计清错期望精确增加上电一帧，失败仍挂起 | 通过 |
| C：正向动作与开关重拨 | test_reset_action：PASSIVE/OFF/零命令、清错恰好一次、零位/故障不改、同档不重发、重拨发布、enable 关闭沿保持原行为 | 通过 |
| C：序列、边界、窗口 | test_reset_sequence：中/右起步缺首左、单来回、399/400/401 和 1659/1660/1661、3000 ms 可触发/3010 ms 超时、S2 超时最左重起、超时后重试、重复帧与回绕 | 通过 |
| C：途中失联和急停锁存 | test_reset_interruption：三个阶段分别中断于超时/failsafe/lost；test_reset_estop：外部急停与遥控急停均保持，原规则仍能释放遥控急停 | 通过 |

- 全套结果：原 test/run_tests.sh 未改，16 组全部通过；保留原 RC 33649 项断言，扩展后 RC 37970 PASS/0 FAIL；轮电机 31 场景、4263 PASS/0 FAIL；底盘 (IGNORE_LEGS,TROT_DRIVE)=(0,0)/(0,1)/(1,0)/(1,1) 分别 16062/18462/16070/18470 PASS，均 0 FAIL；腿高接线 2247 PASS。沿用 RC 编译 -DAPP_CHASSIS_IGNORE_LEGS=0，头文件默认仍为 1。
- 固件：cmake -S "." -B "build" -G Ninja 与 cmake --build "build" --parallel 4 成功，60 步编译链接；仅预期台架 #warning 和相应 C 扩展警告。build/dog_test.elf 大小 2220852 字节，修改时间 2026-10-07T11:28:23+08:00；FLASH 77668 B、DTCMRAM 9624 B。日志位于 build/rc_reset_{tests,configure,build}.log。
- 选择与风险：先 pwd 确认 D:/ELECT/dog_monster/dog_test；C:/Users/34903/dog_test 不存在，选择当前实际工程。规范中 lost 帧“不推进”与测试“中途 lost 必须复位”存在差异，选择立即清除部分手势，但在线状态仍容忍短暂丢帧。只修改指定的四个 App 文件、两个测试文件并追加本节；未修改测试脚本、底盘、腿或协议文件，所有构建产物在 build/ 内。按要求删除 D:/ELECT/dog_monster/dog_test/.tmp_rc_reset_prompt.txt。未提交、烧录、调用 openocd 或操作硬件。
- 手势不释放急停；SB/SC 必须再拨一次。清错依赖电机反馈失能：轮在 RUN 时先由底盘 OFF 释放，再由电机状态机失能，随后发送清错；急停有效时原电机优先级仍使清错挂起。测试用反馈桩验证，不代表实机失能时延或故障已实际消除。

## 失联后释放轮子 / SC 拨档诊断

- 实现：app_rc.c 第 29、171、257、351～365 行增加 loss_ms/pending、取消和一次性 OFF 请求；只有实际执行原失联分支才挂起。默认先 HOLD 2000 ms，届时只写 mode_req=OFF；0 当拍释放，0xFFFFFFFFu 永久 HOLD。恢复、关闭沿、再次使能沿和 reset_all 均清 pending。保持原腿收步/TROT→STAND、急停、SC/SB 去抖及同步；不直接写轮电机。app_rc.h 第 21、73 行补充说明和受 #ifndef 保护的宏。新增局部状态且复用原底盘失能职责，遵循 KISS/DRY/SRP/YAGNI。
- 文件：仅修改 app_rc.c、app_rc.h、test/test_app_rc.c、test/run_tests.sh，并在本文件末尾追加本节。脚本第 95 行起接入三个 RC 变体，每个仍显式 APP_CHASSIS_IGNORE_LEGS=0；底盘四组合不变，app_chassis.h 默认仍为 1。

| 要求 | 用例 | 结果 |
| --- | --- | --- |
| A(a)(i)：停车、截止拍、仅释放一次、回绕 | start_loss/test_loss_release（第 499/514 行）：停发与连续 lost；DRIVE 非零双轴，失联当拍清零/HOLD；逐 10 ms、截止前 1 ms、截止拍；手动改 DRIVE 后不覆盖；loss_ms 位于 UINT32_MAX 前并跨回绕 | 通过 |
| A(b)(c)：恢复与重拨 | test_loss_release：放开前恢复，跨旧截止时间仍 HOLD；放开后恢复及同档保持 OFF，SC 换档稳定才发布 | 通过 |
| A(d)(e)(f)：取消与台架保护 | test_loss_release：关闭沿按既有 HOLD/enable=0 释放，后续手动值不覆盖；恢复后完整复位手势、跨旧截止时间；再次离线使能和从未在线使能，300 拍不改 mode_req | 通过；复位采用允许的恢复后手势路径 |
| A(g)：监视零写入 | test_monitor_only/check_monitor：保留原全字段哨兵，额外失联 300 拍，急停初值 0/1 | 通过 |
| A(h)：宏边界 | default/immediate/forever 三变体；永久保持检查 2000、60000、0xFFFFFFFE、0xFFFFFFFF ms；立即释放当拍 OFF | 通过 |
| B(i)：全部 6 方向 | test_sc_flip_diagnostic（第 575 行）：14 ms 到帧/10 ms tick，N=1..8，直达/经过第三档 1/2 帧，共 144 序列；逐新帧断言不足 3 帧不发布、达到 3 帧发布 | 通过，无不变式失败 |
| B(ii)：连续来回 | OFF→DRIVE→OFF→DRIVE，各保持稳定帧数+2，每次逐帧检查发布 | 通过 |
| B(iii)：只读突发报告 | OFF→DRIVE，lost 突发 50/90/110/200 ms；拨档在突发前一好帧、突发中途、恢复同步后，共 12 场景，仅 printf | 见下表 |

| lost 突发 | 突发前拨档/中途拨档最终值（默认变体） | 恢复同步后拨档最终值 |
| --- | --- | --- |
| 50/90 ms | DRIVE；未吞 | DRIVE；未吞 |
| 110/200 ms | HOLD；被恢复同步吸收 | DRIVE；未吞 |

- B 结论：在本次无丢帧矩阵中，已同步在线后的一次稳定拨档均发布，未复现需要重复拨两次。相邻档没有物理中间档，测试将第三档短暂绕行作为额外压力覆盖。好帧年龄超过 100 ms 导致离线、恢复首帧同步时，若 SC 已在目的档，此次拨档被同步吸收，继续保持不再发布；恢复同步之后再拨可正常响应。110/200 ms 并非无条件吞档，取决于拨档相对恢复同步的时序。立即释放变体对应最终 OFF，永久保持与默认均为 HOLD。诊断没有修改去抖或同步行为，也不以突发结果猜测作为 PASS/FAIL 断言。
- 测试：bash test/run_tests.sh 全部 18 组通过。保留原默认 RC 37970 项断言，只有失联当拍期望按宏选择 HOLD/OFF，默认期望不变；新增后默认 51230、立即释放 50430、永久保持 50382 PASS，全部 FAIL=0。底盘 (IGNORE_LEGS,TROT_DRIVE)=(0,0)/(0,1)/(1,0)/(1,1) 分别 16062/18462/16070/18470 PASS；腿高接线 2247 PASS。日志：build/loss_release_tests.log。
- 固件：cmake --build "build" --parallel 4 成功；build/dog_test.elf 修改时间 2026-10-07T11:54:00+08:00，大小 2221052 字节；FLASH 77780 B、DTCMRAM 9624 B。预期台架 #warning 及其 C 扩展警告保留。日志：build/loss_release_build.log。
- 选择与风险：pwd 确认为 D:/ELECT/dog_monster/dog_test；C:/Users/34903/dog_test 不存在，选择 D 盘实际工程。构建产物与日志全部在 build/，保留工作区原有其他改动；按要求删除 .tmp_loss_release_prompt.txt。未提交、烧录、调用 openocd 或操作硬件。失联放开后斜坡可能溜车，保持时间可调；恢复后 SC 必须再拨到另一档。主机测试验证 RC 请求，实际四轮失能/phase 回 IDLE 由已有底盘和电机状态机执行，未作实机时延验证。

## 发送 FIFO 满容忍 / 失联放开后重连清错

- 工程选择：先 pwd 确认并使用唯一目录 D:/ELECT/dog_monster/dog_test。保留已有工作区改动；本次只修改 app_motorQZB.c/.h、app_rc.c/.h、test_app_motorQZB.c、test_app_rc.c，并追加本节。run_tests.sh、app_chassis.*（含 IGNORE_LEGS 默认 1 和故障锁存）、腿、电机协议及 Bsp 均未修改。未提交、烧录、调用 openocd 或操作硬件；日志和产物均在 build/。按要求删除根目录 .tmp_txbusy_prompt.txt。
- 根因：FDCAN3 只有 8 个发送 FIFO 位置，返回 0 表示满、-1 才是真错误；旧代码一律按 TX 故障处理。已确认 MIT 的四轮在 IDLE→使能时可能每轮同时发送失能保活、安全控制、使能，共 12 帧，触发底盘故障锁存。
- 修复：统一 tx_result 区分 1/0/负值；每电机 busy/busy_since 用无符号差计时，默认连续忙达到 100 ms 才 TX 故障，负值立即故障。暂忙逐拍重试且累计输出 tx_busy；成功清忙。仅成功更新 last_stop/last_retry 或消费 clear_error；stop_pending 保证强制失能遇忙后不被旧保活周期阻挡。安全帧忙保留 IDLE/CONFIG，首使能帧忙进入 ENABLING 且下一拍立即重发；ENABLING 安全帧仍每拍发送，总超时不变。复用一个判定函数，保持阶段职责和现有接口，遵循 KISS/DRY/SRP/YAGNI。
- 削峰：已满足 IDLE 启动条件时跳过无意义的失能保活，每轮最多 2 帧，四轮最多 8 帧。保留 CONFIG 路径保活和不使能时的 20 ms 失能周期。8 槽 FIFO 桩每 2 ms 默认排空 15 帧，只有成功入队且排出的参数/状态帧生成回包，排空速率可置 0 模拟堵死。
- 遥控：实际失联放开置 loss_released；使能期间重连且该标志有效时仅请求一次四轮清错，然后清标志，模式仍 OFF、开关仅同步，须再拨 SC。关闭沿、reset_all 和重连消费均清标志；未放开重连、首次上线、使能沿及监视模式不额外清错。沿用既有清错入口与监视隔离，不增加底盘写入职责。

| 要求 | 用例 | 结果 |
| --- | --- | --- |
| A(a)(c)(d)：逐发送点暂忙、原阶段重入、使能立即重试、清错不丢不重复 | busy_sites：13 个发送位置，逐点 4 拍返回 0 后恢复；IDLE/CONFIG 安全帧与使能帧、CONFIG 保活/参数、ENABLING 安全帧/重发、RUN、stopping 首次/重发、IDLE 保活、0xFB；逐拍断言状态、成功帧数、重试次数和 tx_busy | 全通过，每点 tx_busy=4，恢复后完成 RUN/IDLE/单次清错 |
| A(b)：真错误与连续忙截止 | busy_sites 逐点 -1；transmit_failures 保留原四发送点与故障断言，0 先验暂忙再验持续堵塞；busy_deadline 从各发送点进入连续全忙，99 ms 不故障、100 ms TX，另逐拍覆盖 8 个不被其他成功帧打断的单点 | 全通过；原 clear_once 的立即发送错误改用 -1，未删除原断言 |
| A(b)语义边界：单点忙但其他帧成功 | intermittent_success：CONFIG 参数/安全帧及三条使能发送路径连续单点忙超过 100 ms，其他发送成功清忙，最终仍由原 500 ms 阶段超时处理；另验证 RUN 成功后重新计时 | 全通过；详见下述要求冲突选择 |
| A(e)：四轮反复 0↔1、保活边界削峰 | fifo_switch_stress：2/4/6/18/20/22/38/40/42/98/100/102/198/200 ms 共 14 档，每档 12 循环；逐次完成 RUN/IDLE，逐拍禁止 IDLE 启动失能帧且每电机尝试/入队≤2；另每 2 ms 真正翻转 120 拍后完成最终使能与失能 | 全程无 TX 故障，最坏总入队 8 帧/拍，FIFO 满 0 次、tx_busy 总计 0 |
| A(e)补充：保留 CONFIG 保活造成的 FIFO 满及全堵塞 | fifo_config_boundary：参数确认与 20 ms 保活同拍；fifo_stall：排空速率 0，短暂堵塞后恢复或持续 100 ms | CONFIG 满 2 次，tx_busy=[0,0,1,1]，全部恢复 RUN；短堵每轮 tx_busy=4；持续堵塞每轮 tx_busy=50 后 TX；峰值均 8 帧 |
| A(f)(g)：保活、强制停机重试、回绕 | busy_wrap_and_stop_retry：IDLE 20 ms 保活；上次 stop 尚不足 20 ms 时强制停机忙后下一拍重发；失能推迟 98 ms 后恢复并恢复 20 ms 周期；busy_since 跨 UINT32_MAX，99/100 ms 截止 | 全通过，98 ms 延迟恢复场景 tx_busy=49 |
| B(a)(b)(f)(g)：放开重连、短失联、二次短失联、复位 | test_reconnect_clear，沿用 request_clear 桩计数；重连/同档后 OFF、不写腿命令、SC 再拨；复位自身恰好清一次，后续短失联不继承旧标志 | 三变体全部通过 |
| B(c)(d)(e)：首次上线、监视、关闭沿清标志 | test_reconnect_clear：三种首次上线/使能组合、完整监视失联/等待/重连并逐字段检查哨兵、放开后关闭再离线使能或同拍上线使能 | 三变体全部通过，均不额外清错 |
| B(h)：0 / 0xFFFFFFFFu | test_reconnect_clear + 原 test_loss_release/test_reset_interruption；0 变体既有复位计数断言精确计入新增重连清错，其他断言保留 | 0 失联当拍放开、每次重连清一次；FFFFFFFF 永不放开、重连不清 |

- 最终验证：bash test/run_tests.sh 全部 18 组通过、FAIL 均为 0，脚本未改。修改前电机基线 31 场景/4263 PASS；最终电机 38 场景/165737 PASS。RC 默认/立即/永久分别 51339/50539/50491 PASS；底盘 (IGNORE_LEGS,TROT_DRIVE)=(0,0)/(0,1)/(1,0)/(1,1) 为 16638/19038/16646/19046 PASS（输出结构增大使既有逐字节哨兵检查数量增加）；腿高 2247 PASS。其余组件/协议测试全部通过。日志：build/txbusy_baseline.log、build/txbusy_tests.log。
- 固件：cmake --build "build" 成功，build/dog_test.elf 修改时间 2026-10-07T12:38:10+08:00，大小 2227044 字节；FLASH 78132 B、DTCMRAM 9672 B。预期台架 #warning 及 C 扩展告警保留。日志：build/txbusy_firmware.log。
- 要求冲突与选择：严格遵循“任意成功发送清除此电机忙计时”。因此只有某个使能/参数帧持续返回 0、但该电机其他帧成功时，不满足“连续忙”，不能同时保证该单点满 100 ms 就 TX；这类场景保持原 500 ms 阶段超时。测试分别验证单点忙和无成功帧的全忙，未用改按帧计时或降低安全帧频率规避规则。每次使能/失能均完成至少需两拍反馈，2 ms 翻转无法同时保证每个被取消请求到达 RUN/IDLE；完成型压力用例最短间隔 4 ms，另覆盖真正 2 ms 抢占翻转与最终收敛。
- 延迟与风险：FIFO 满时连续无成功发送最长容忍 100 ms 才判 TX 故障（在达到阈值后的发送尝试检查，受 2 ms tick 调度影响）；真错误仍立即故障。失能遇忙每拍重试，FIFO 恢复后通常下一拍、即至多约 2 ms 再尝试；容忍窗口内可推迟约 100 ms，已测试 98 ms 恢复。持续堵死时进入故障不等于失能帧已送达，物理失能延迟无有限保证；故障内 stop 仍尽力发送，底盘故障锁存不改。重连自动清错只在失联已经放开后触发；未放开不清，实际 0xFB 仍受原在线、输入失能、反馈失能条件约束。本次均为主机模型验证，没有实机时延结论。

## 架构规范化与重命名

腿电机 App/协议统一为 SHS，轮电机统一为 QZB；文件与符号对照见 [RENAME_MAP.md](RENAME_MAP.md)。
Component 使用自有帧和 ops 注入发送、时钟、临界区能力，App 静态适配负责逐字段转换。
app_scheduler.c 的 app_can_attach() 在 CAN 启动前依次初始化两套电机并登记三路回调；task_init/app_ctrl_init 不再重复初始化电机。
遥控字段为 sw_legs，日志 CSV 列名保持不变；控制算法、常量和原有测试断言不变。
四阶段测试、固件大小及验证证据见 [完整报告](../RENAME_REPORT.md)。
