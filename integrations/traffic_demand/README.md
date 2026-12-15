# TrafficDemandGenerator v0.2.0

CARLA 1.0 研究预览版。包含有向车道拓扑适配、压力需求估算、冻结车流生成、信号控制、必要换道协调、真实边界出口审计，以及排队和旅行时间统计。v0.2.0 整合 v10.3 长停风险修复，并保留 v0.1 发布中的路口冲突区准入、必要换道交接保护、前向安全限制和环岛冲突保护。运行摘要中的 `coordination_version` 使用 `v10.3`。

长测仍未达到整体验收：现有 350 m 长停结果在不同批次间不一致，三图实验也仍有截止在网车辆和入口等待增长。发布版本保留实验状态，不能据此认定长测稳定通过。

## 复用 DriveSignalLab 的内容

- 七张 OpenDRIVE 地图与地图清单来自 `maps`，安装时按固定提交和文件哈希提取。[地图数据](https://github.com/tanker-alt/DriveSignalLab/tree/bb54f6fc48cbf3c5415c87aa8f0b07cef0ab9de5/maps/MapDataset)
- 七图 v9 长测使用 `closet_3x3` 作为三叉 3×3 工况。安装脚本从本目录的 `configs/maps` 安装该地图，`configs/signals` 提供按地图清单编译并校验的配时。历史 `t_3x3` 配置可用于对照。
- 基础交通流评估器来自 `feat/collection-evaluation`。本目录按哈希恢复 v9 使用的逐路口队列统计和网络出口聚合。[评估器](https://github.com/tanker-alt/DriveSignalLab/blob/46ddd66d4d59cf2875754d669389e856f066fc92/EvaluationMetrics/evaluation/traffic_efficiency.py)
- 主工程信号控制及示例相位分别见 `feat/single-junction-signal-controller` 与 `maps`。本目录提供已经校验的冻结信号配置及来源脚本指纹，供复现实验直接使用。[信号控制](https://github.com/tanker-alt/DriveSignalLab/tree/29038c91fc04473cb53d127d8369d78d971a57e3/signal_control) · [环岛示例相位](https://github.com/tanker-alt/DriveSignalLab/blob/bb54f6fc48cbf3c5415c87aa8f0b07cef0ab9de5/maps/MapDataset/roundabout4_8groups/phase_example.json)

## 运行 v0.2.0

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

## v0.1（v9）历史实验基线

2026 年 12 月 1 日批次覆盖七图 0.80 档、30 和 40 km/h，共 14 组，全部通过出口审计。其中六张非环岛图的 40 km/h 配对工况，实际通过率为 93.11%，理想通过率为 98.97%。这些数值对应服务器历史批次 `full_candidate_junction_conflict_window_a080_1201`。上面的命令会重新生成场景。复跑历史工况需要原批次冻结的场景和配时文件。

运行器 `src/traffic_demand/runtime/carla_runner.py` 的冻结 SHA-256 为 `08d1f30801ceca51314b08f1a4048038967be1debd9147b6cbadd87c98a3672a`。发布目录的 `toolkit.py` 保留分支的单测和 CARLA 1.0 原生载图入口。
