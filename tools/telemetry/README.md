# STM32H723 RTT 遥测

## 操作

在工程根目录执行。默认硬件为纯四足。应用层硬件与安全配置的统一入口是 `USER_FILE/App/app_config.h`。如使用 CMake 命令行覆盖，覆盖值会保存在该构建目录的 CMake 缓存中。默认开启遥测，构建产物包括同目录配套的 ELF 和 `telemetry/schema.json`。

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build

# 人工确认硬件就绪后，按原流程烧录 build/dog_test.elf 并启动固件
openocd -f ./openocd.cfg

# 固件运行后采集，等待终端显示 accepted frames 和 identity matched，再开始操作遥控器
python3 tools/telemetry/capture.py --name chassis_test
```

轮腿版可在独立目录构建。使用与这份 ELF 对应的固件采集。双探头同时接入时，`--serial` 可指定 CMSIS-DAP 的 USB 序列号。

```bash
cmake -S . -B build/wheel -G Ninja -DCMAKE_BUILD_TYPE=Debug -DAPP_WHEEL_ENABLE=1
cmake --build build/wheel
python3 tools/telemetry/capture.py --name wheel_test --elf build/wheel/dog_test.elf
```

采集工具启动独立的 OpenOCD，通过 usb_bulk、请求 20 MHz SWD、10 ms RTT 轮询连接 Up 0，默认仅监听 127.0.0.1:9090。采集子进程关闭 GDB、Telnet 和 Tcl 服务。已有 OpenOCD 或 RTT 端口被占用时，错误原因写入实验目录。工具使用 Python 标准库，实时采集需要 `openocd` 和 `arm-none-eabi-nm` 在 PATH 中。本机优化版使用 `export ROSYS_OPENOCD="$HOME/Projects/swd-performance-lab/bin/openocd-rosys"` 选择，也可通过 `--openocd` 指定。默认按 ROSYS_OPENOCD、PATH 中的 openocd-rosys、本机台架 ~/Projects/swd-performance-lab/bin/openocd-rosys、PATH 中的 openocd 顺序选择。普通 openocd 仍可显式选择。台架优化版使用设备报告的 8 包窗口、32 KiB RTT 读取块，并校验 STA 序列号。通过 `--swd-khz`、`--poll-ms` 可覆盖请求值，两者均写入实验元数据。

按 Ctrl+C，程序短暂收尾接收、关闭服务并生成 `captures/<时间>_<名称>.zip`。包内包含原始字节、实验元数据、有效 schema、OpenOCD 日志、分组 CSV 和质量报告。将该 ZIP 交给分析者，先查看 `summary.md`。历史实验可以单独重解析：

```bash
python3 tools/telemetry/analyze.py captures/<时间>_<名称>/
```

## 固件遥测开关

`app_config.h` 中 `APP_TELEMETRY_ENABLE` 默认 1u，独立于默认 0u 的 `APP_WHEEL_ENABLE`。例如在纯四足构建中关闭遥测：

```bash
cmake -S . -B build/control -G Ninja -DCMAKE_BUILD_TYPE=Debug -DAPP_TELEMETRY_ENABLE=0
cmake --build build/control
```

关闭时采样调用在预处理阶段消去，CMake 排除生成器、遥测源码和 SEGGER RTT，并移除该构建目录先前的生成 C/H 和 schema。DWT 初始化、500 Hz 控制和 `g_ctrl` 继续运行。恢复遥测可在同一目录将 CMake 覆盖值改为 1；用 `-UAPP_TELEMETRY_ENABLE` 可恢复使用头文件默认值。采集工具在启动 OpenOCD 前检查 ELF 是否含有遥测。历史实验总是使用实验目录内的 schema，包括 R06 的三个配置项版本。

## 配置与链路

编辑本目录的 `telemetry_config.json`。按组设置 `enabled`、`hz`，按字段设置 `enabled`。同组启用字段共享时间戳和频率。System 身份前缀及健康字段为采集起点和质量统计所需。CMake 用实际编译参数预处理 `app_config.h`，生成采样代码、编码代码及 schema，并在编译时核对源成员类型和维度。变更后重新构建和烧录。纯四足模式强制关闭 Chassis、Motor QZB；RC 来源为 100 Hz，其余来源最高 500 Hz。手工检查生成器时可输出到临时目录：

```bash
python3 tools/telemetry/generate.py --compile-commands build/compile_commands.json --out /tmp/dog-schema
```

新增普通组时，在 JSON 填写唯一的字节 ID、名称、`headers`、`owner`、`when`、频率和字段。字段示例为 `{"name":"wheel_velocity","type":"f32","axes":["leg"],"enabled":true,"unit":"rad/s","meaning":"Measured wheel velocity","source":"g_motorQZB[].fb.vel"}`。每个 `[]` 对应一个已声明轴。来源仅接受 C 标识符、成员和数组索引占位符；只读函数须使用已审核的 accessor。普通组可共享任务，组号可不连续。任务轴来自启用的任务声明，组轴按 ID 排列。编译时会检查任务与真实调度表的顺序、分频、C 字段类型、数组维度和载荷长度。新增实际控制任务还须登记 `app_ctrl_tasks.def`。

TIM6 依次执行 IMU、RC、Legs、Chassis、SHS、QZB。RC 每五拍执行，轮电机开关控制 Chassis 和 QZB。每个到期业务任务返回后，生成的分派函数对其所属数据组独立分频并复制快照。应用层 QZB 输入由同拍底盘先写；每台电机只保留本拍已校验的命令和所需反馈。CAN IRQ 优先级 0 可抢占 TIM6 的 5；SHS/QZB 在各自中间件短临界区取得节点副本，QZB 的反馈和参数确认在同一次保护内读取。后续状态机和遥测读取应用副本。SWD 手工写多字段不具备事务语义。

TIM6 独占 8 槽 FIFO 的生产端，Main 独占消费端。快照发布和槽位释放均使用 release/acquire。Main 每次最多编码和发送两帧。队列满则丢整份样本，RTT 满则丢整帧。生成器验证帧容量，发送前再检查实际编码长度；不匹配计入 System 的 `encode_drop`。组序号覆盖所有采样尝试。

时间戳零点为定时器启动前、遥测初始化结束时读取的 CYCCNT。正常运行期间仅 TIM6 更新 64 位累计周期；Main 用初始化时的固定内核频率换算 µs。两次更新必须相隔小于 2³² 个周期，100 MHz 时约 42.95 秒。DWT 失败时控制照常运行，System 报告失败状态，时间戳为 UINT64_MAX。

Ctrl 在下一拍入口、覆盖任务数组之前发布上一已完成拍的执行时间、任务时间、拍号和逻辑毫秒。帧头时间是快照时刻，首拍没有前一拍可发布。若停拍，最后一拍的耗时无法在后续 Ctrl 中报告。SWD 在拍间直接读 `g_ctrl` 时，任务数组及拍号已推进，`exec_us` 的发布会晚一拍。控制函数计时从入口首个 DWT 读数开始，到 System 拍末采样和计数更新后的 DWT 读数为止，含上拍统计发布、两端采样、业务任务与期间的抢占。最终保存周期差、函数进出、异常进出及 HAL 分发位于区间外。`overrun_count` 按原始周期严格超过预算累计并饱和，无法统计所有遗漏的硬件更新事件。System 的 `sample_max_cycles` 记录每组分频和快照钩子内部的最大周期数，System 自身本次耗时在后续帧可见。

V1 帧由 A5 5A、版本 u8、组 ID u8、载荷长度 u16、组序号 u32、时间戳 u64、载荷和 CRC u16 构成。浮点采用 binary32。CRC-16/CCITT-FALSE 覆盖版本至载荷末尾，固定开销 20 B，载荷上限 1024 B。

## 有效采集区间

OpenOCD 只读当前 ELF 中的 `telemetry_system.attempts[0]`，记录连接时下一次 System 采样的序号。PC 将全部收到的字节写入 `raw.bin`；从达到该序号、且身份匹配的 System 帧开始导出，按该帧内各组的尝试计数检查后续序列。新 schema 标识单 FIFO，水位后再出现先前样本或跨组有效时间戳倒退会触发隔离；旧归档继续用双队列规则过滤滞后的历史帧。身份校验同时比较有效 schema SHA-256 的前 64 位和实际 Flash 装载镜像的 CRC32。CRC32 假定从向量表到 `_sidata + (_edata - _sdata)` 的 Flash 装载字节连续，PC 依 ELF32 的 PT_LOAD 物理地址核对这段范围。更改链接布局、引入空洞或额外 Flash 区段时须复核两端算法及覆盖范围。元数据另存完整 ELF SHA-256；Git 和 dirty 状态描述采集时的工作区。

组序号按模 2³² 比较。序号或时间戳出现倒退、身份变化时，工具标记异常并隔离后续数据；持续收不到 System 心跳时结束采集。各组使用自己的时间轴。报告区分已观测帧之间的序号缺口、两份有效 System 报告之间的队列及 RTT 丢弃增量。三者可能重叠。首尾损失、缺少参照样本时的频率及计数增量均为未知。CSV 的首批样本可能相距不同时间；未观测到的帧不补写。

水位是对齐的 32 位只读值。TIM6 先增加尝试计数再发布快照；若 SWD 恰好在二者间读取，采集会从下一次成功送达的合格 System 帧开始。起点前异身份的旧帧只计入积压；在水位附近观察到同身份 System 的时间或序号倒退会隔离后续数据。半范围比较要求两次参照间少于 2³¹ 次尝试。V1 只携带固件身份，同一镜像的两次启动可有相同标识。若重启期间没有参照帧、重启后计数已追平，或长时间停拍导致 CYCCNT 多次回绕，仅靠归档不能证明连续性。首尾及这些区间的损失应视为未知。

RTT 配置在加载官方目标脚本之前设置 `WORKAREASIZE=0`。OpenOCD 0.12.0 在拦截硬件 init 的离线检查中返回 `stm32h7x.cpu0 cget -work-area-size = 0`。

`openocd_rtt.cfg` 使用运行中目标的 examine、RTT 和内存访问，采集启动及退出命令未请求 reset、halt 或烧录。本机 OpenOCD 0.12.0 的 STM32H7 examine-end 钩子会写调试时钟和看门狗冻结配置；RTT 读取也会推进环形缓冲区读指针。人工验收时可在受控台架对照启动、退出和重连前后的控制拍号、复位原因及独立时间参照。实际暂停还须用外部时间参照检查，单看随内核暂停的 DWT 无法排除暂停。

元数据中的 `stop_requested_utc` 是收到 Ctrl+C 的 UTC 时间，`end_utc` 是收尾接收结束的时间。接收频率使用首末有效 MCU 时间之间的实际到达行数；`timestamped_hz` 仅统计该区间内带有效时间的行。Ctrl 样本均值/峰值只代表实际接收的抽样；固件历史峰值和首末有效报告间的未饱和超时增量另列。采集错误写 `end_reason/error`；导出或 ZIP 失败写 `analysis_status/analysis_error`。采集入口退出码 1 表示采集失败且解析完成，2 表示解析失败。保留原始文件后可独立重跑 analyze。

## Robot Observation System 的复用边界

| 路径 | 当前职责和可复用位置 |
|---|---|
| MCU 时间与生产 | `bsp_dwt` 独立提供原始周期。遥测内部扩展为 64 位周期并在 Main 换算为 µs。TIM6 独占一条队列的生产端，`snapshot` 负责时间戳、组序号、容量和队列丢弃统计，生成的 `telemetry_snapshot` 负责读应用变量。 |
| MCU 消费 | `drain_one` 取槽，生成的 `telemetry_encode` 编码载荷，`telemetry_wire.h` 提供通用 V1 包头、标量和 CRC。只有 Main 写 RTT。新增 TIM6 业务组可复用同一 FIFO 和生成器；须核算采样开销、队列容量和链路带宽。 |
| PC 解码 | `protocol.SchemaDecoder(schema).feed(bytes)` 增量输出含 group_id、sequence、timestamp_us、fields 和原始字节偏移的帧；流结束时传 `final=True` 并取完迭代器。字段按 schema 的轴展开。解码器仅依赖 Python 标准库。 |
| PC 有效实验与导出 | `session.Session(schema, metadata).feed(bytes)` 在同一解码器上执行身份、水位和连续性检查。实时 TCP 和历史 raw.bin 分别由 capture、analyze 喂入；多个分析器可以消费同一批已验收帧。CSV、质量报告和 ZIP 由 analyze 导出。 |

Telemetry 可据此分析控制数据。未来 MCU Profiler 的动态耗时、负载和短时 Trace 可复用时间基准、队列规则、帧协议和实验记录；静态内存分析直接读取芯片资料、ELF、MAP 和链接脚本。MuJoCo Viewer 可从实验记录或已验收帧读取关节及姿态，使用归档 schema 的轴序、单位和坐标约定。机器人模型、运动映射、回放调度和系统辨识属于后续工作。本阶段协议维持 V1，沿用现有组号。

## 默认数据量与离线测试

| 组 | 默认主要字段 | 纯四足 / 轮腿帧长（含 20 B） | 频率 |
|---|---|---:|---:|
| System | 身份、时钟状态、尝试数、两处丢弃数、发送数、队列占用、RTT 可用量、采样耗时 | 213 / 213 B | 1 Hz |
| IMU | 姿态、原始及修正角速度、加速度、初始化、KF 噪声、有效性、样本数 | 74 / 74 B | 50 Hz |
| RC | 16 个通道、使能、开关、急停、步长、帧龄、校准与接收统计 | 104 / 104 B | 50 Hz |
| Legs | 模式、零位、故障、关节角、足端实测与目标、虚拟力、关节力矩、相位、姿态修正及参数 | 285 / 285 B | 50 Hz |
| Chassis | 使能、模式、前进/转向输入、轮速限幅、目标与反馈、在线/运行掩码、故障 | 关闭 / 70 B | 50 Hz |
| Motor SHS | 共享急停、八电机使能、请求与实际模式、目标、阶段、故障、轴错误/状态、位置、速度、力矩与接收数 | 261 / 261 B | 50 Hz |
| Motor QZB | 四轮命令与增益、清错、阶段、故障、反馈、在线状态和通信计数 | 关闭 / 284 B | 50 Hz |
| Ctrl | TIM6 启动状态、整链与各任务的本拍及最大耗时、超时、拍号、控制时基 | 57 / 65 B | 50 Hz |

上表是默认配置的计算值，总计 39263 / 57363 B/s，不含链路封装和 SWD 轮询开销。SEGGER Up 0 在 DTCM 分配 65,536 B，可用 65,535 B。断开动力的静态测试记录保存在 USB-SWD 性能实验目录，实际运动、改变距离和遮挡后的表现待独立验收。

```bash
sh tests/wheel/run.sh
sh tests/dwt/run.sh
python3 tests/telemetry/test_pipeline.py
```

第三项在临时目录验证轮电机和遥测的四种组合及同目录切换，使用本机回环 TCP 和模拟 OpenOCD 子进程验证采集生命周期。测试不需要调试器。
