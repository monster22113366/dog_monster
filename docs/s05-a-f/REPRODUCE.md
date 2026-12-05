# 复现与档案导航

在经过审核的 S05-A 工作区中应用包内 implementation.patch，或使用本次工作的当前工程。补丁相对 dot 冻结的 S05-A 源码生成，包含原 Git HEAD 之后已经存在的 S05-A 前置实现所依赖的文件上下文。源文件起点可用 dot 原归档的 src 目录。研究归档中的 OSQP 和语料原始来源列在 F00。

从工程根目录运行：

```bash
bash tests/control/reproduce_af.sh
```

复刻基线比较时，将 ZIP 解压后把 S05_LEGACY_BASELINE 指向 baseline/Legacy。要复算 E04，将 S05_E04_CSV 指向原采集目录下 data/legs.csv。获得本地 loopback 权限后，可用 S05_LOOPBACK=1 运行全部 17 项遥测用例。测试中的 socket 使用本地模拟 OpenOCD 进程。构建及所有测试均为离线任务。

包内 audit-input 保留 dot 独立测试源码和必要证据。audit-replay.sh 在当前实现上构建它们，并分别报告退出码。原夹具的缺陷断言保留，测试成功含义参见 F05。S05-A-F 的替代真值夹具在 tests/control/fixes.c、tests/control/app.c、tests/wheel/rc.c。基线的独立 NumPy 审核及当前 C/标准库输出是独立证据。

- reports 中有分阶段说明、逐条 AR 状态和设计需求追踪。
- evidence 中有自适应曲线、起立和步态 CSV、E04 复算、新旧回放和测试日志。
- firmware 中有各配置的 ELF/MAP、烧录加载镜像、生成 schema、符号及栈报告。最终 NEXT ELF 专供离线审阅。
- baseline 中有改动前 Flash 镜像、schema、原工作区状态及基线测试。
- SHA256SUMS 覆盖归档中的所有证据文件。
