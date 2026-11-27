# TrafficDemandGenerator v0.1.0

CARLA 1.0 研究预览版。包含有向车道拓扑适配、压力需求估算、冻结车流生成、信号控制、必要换道协调、真实边界出口审计，以及排队和旅行时间统计。以第二次复跑为实验基线。

## 复用 DriveSignalLab 的内容

- 七张 OpenDRIVE 地图与地图清单来自 `maps`，安装时按固定提交和文件哈希提取。[地图数据](https://github.com/tanker-alt/DriveSignalLab/tree/bb54f6fc48cbf3c5415c87aa8f0b07cef0ab9de5/maps/MapDataset)
- 基础交通流评估器来自 `feat/collection-evaluation`。本目录的补丁增加了第二次复跑使用的逐路口队列统计和网络出口聚合。[评估器](https://github.com/tanker-alt/DriveSignalLab/blob/46ddd66d4d59cf2875754d669389e856f066fc92/EvaluationMetrics/evaluation/traffic_efficiency.py)
- 主工程信号控制及示例相位分别见 `feat/single-junction-signal-controller` 与 `maps`。本目录提供已经校验的冻结信号配置及来源脚本指纹，供复现实验直接使用。[信号控制](https://github.com/tanker-alt/DriveSignalLab/tree/29038c91fc04473cb53d127d8369d78d971a57e3/signal_control) · [环岛示例相位](https://github.com/tanker-alt/DriveSignalLab/blob/bb54f6fc48cbf3c5415c87aa8f0b07cef0ab9de5/maps/MapDataset/roundabout4_8groups/phase_example.json)

## 运行第二次复跑基线

环境为 CARLA 1.0 服务端、同版 Python API 和 Python 3.12。运行必要换道接管时，请将 CARLA 1.0 发布包的 `PythonAPI/carla` 加入 `PYTHONPATH` 以加载官方 Agents，并在同一虚拟环境安装 NumPy 和 SciPy。仅相机录像需要 Pillow。运行端口需指向空闲 CARLA 实例。

在 DriveSignalLab checkout 中执行以下命令。示例使用异构 3×3 的 0.50 档、seed 42、30 km/h 和 1,800 秒持续注入。准备脚本还会生成同图其余长测档与短测档。复跑请使用新的输出目录。

```sh
cd integrations/traffic_demand
python tools/prepare_dependencies.py
python toolkit.py check
python tools/prepare_pressure.py heterogeneous_3x3
python toolkit.py run --scenario outputs/matrix/heterogeneous_3x3/a050/scenario \
  --signal-plan configs/signals/heterogeneous_3x3.json \
  --output outputs/replay_a050/run --host 127.0.0.1 --port 2000 --tm-port 8000 \
  --no-rendering --max-active 1000 --drain-timeout-s 600 \
  --target-speed-kmh 30 --coordination-mode tm_with_recovery --lane-task-execution
python tools/validate.py outputs/replay_a050/run
python tools/audit_routes.py outputs/replay_a050/run .
```

切换地图时，请同时替换生成参数、场景目录和信号配置。运行器使用加载后经信号车道校验的 OpenDRIVE，可用 `toolkit.py load <地图>` 单独载图，再用 `--reuse-world` 重用该空闲世界。结果在运行目录内输出 `summary.json`、`events.jsonl`、`trips.jsonl` 和 `flow_observation.json`。有车辆在截止时仍在网，或有车辆使用备用出口时，运行器可能返回非零。应结合汇总、通过率和出口审计判断。

## 已验证范围

30 km/h、seed 42 下，异构 3×3 的四个压力档理想通过率为 97.89%–99.77%，结束通过率为 87.24%–99.27%。纯四叉 1×6 的 0.50 档 1,820 辆均平安驶出。异构环岛 3×3 已对账的三个档位理想通过率为 77.92%–94.39%。后续将使用独立种子和新异构拓扑验证 95% 理想通过率目标，并保留两张纯四叉的协调层回归。

基线源码归档 SHA-256 为 `abcafa9f5c2c3e2b5000f26bbf36f0f8a70d3faec6a08c424349fea101b0a1ca`。本分支额外提供本地依赖恢复、场景准备和 CARLA 1.0 原生载图入口。
