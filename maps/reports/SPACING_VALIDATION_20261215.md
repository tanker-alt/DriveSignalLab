# 地图同步与验证（2026-12-15）

原版10图归档至350，698个旧文件按Git blob逐字节校验一致。500/800各7图沿用旧分支目录名，地图内部名称和原始字节保留。对应关系与SHA-256见 [同步清单](spacing_publication_20261215.json)。

|地图路径（maps下）|测试环境|通过|最大跟踪误差m|碰撞|
|---|---|---|---:|---:|
|[MapDataset/500/cross_1x6](../MapDataset/500/cross_1x6/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.500|0|
|[MapDataset/500/cross_3x3](../MapDataset/500/cross_3x3/README.md)|Windows CARLA 0.9.15 (2026-12-11); not included in 2026-12-15 CARLA 1.0 batch|是|0.649|0|
|[MapDataset/500/heterogeneous_1x6](../MapDataset/500/heterogeneous_1x6/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.500|0|
|[MapDataset/500/heterogeneous_3x3](../MapDataset/500/heterogeneous_3x3/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.755|0|
|[MapDataset/500/heterogeneous_3x3_roundabout](../MapDataset/500/heterogeneous_3x3_roundabout/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.760|0|
|[MapDataset/500/t_1x6](../MapDataset/500/t_1x6/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.728|0|
|[MapDataset/500/t_3x3](../MapDataset/500/t_3x3/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.755|0|
|[MapDataset/800/cross_1x6](../MapDataset/800/cross_1x6/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.500|0|
|[MapDataset/800/cross_3x3](../MapDataset/800/cross_3x3/README.md)|Windows CARLA 0.9.15 (2026-12-11); not included in 2026-12-15 CARLA 1.0 batch|是|0.652|0|
|[MapDataset/800/heterogeneous_1x6](../MapDataset/800/heterogeneous_1x6/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.500|0|
|[MapDataset/800/heterogeneous_3x3](../MapDataset/800/heterogeneous_3x3/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.759|0|
|[MapDataset/800/heterogeneous_3x3_roundabout](../MapDataset/800/heterogeneous_3x3_roundabout/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.759|0|
|[MapDataset/800/t_1x6](../MapDataset/800/t_1x6/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.739|0|
|[MapDataset/800/t_3x3](../MapDataset/800/t_3x3/README.md)|CARLA 1.0 Linux / Python 3.12|是|0.757|0|

CARLA1.0批次共12图，788个原生信号灯的ID和车道绑定通过，完整路线累计54.13km、全部实际路口覆盖、环岛绕行完整、零碰撞。车辆启用物理，无传送/重生，允许误差<2m。静态拓扑检查覆盖每条允许转向、所有接缝双向车道和渐变段/环岛连接；一次完整驾驶沿各图预定路线覆盖全部路口，并非逐条驾驶每条转向。测试使用全绿灯单车，不包含信号相位安全、0.80档车流容量或用户最终目视验收。

首轮旧转向归一化使8图最大误差超限，但路线均完成且零碰撞；从实际车辆读取35度最大转向角及速度曲线后统一复测12图，保持原地图、路线和<2m门限，最终全部通过。本分支发布最终通过报告；早期完整记录和日志留在本地审计包。完整路线后修复抽帧时序并逐图单独补录首路口约12仿真秒GIF，补录未覆盖全程验收报告。

CARLA1.0使用原生场景直接加载，无需美化包。原生灯头/灯杆、草木和标线与v9外观有差异，可见灯位和外观一致性尚未验收。本地Windows0.9.15和服务器Linux1.0环境不同，服务器通过不能证明本机安装损坏。

两张cross_3x3图保留2026-12-11的0.9.15本地驾驶资料，未在本次1.0批次中测试。350目录的原版10图保留旧版相机验收：536信号、1608相机检查；原 `acceptance_summary.json`、`package_validation.json`、`progress_summary.json` 和预览拼图只描述这10图，不能当作新增14图或CARLA1.0外观通过的证据。

仅发布地图、配置、精选渲染图片/GIF、轨迹及验证报告；不包含凭据、环境、CARLA/RoadRunner商业资产或服务器运行日志。
