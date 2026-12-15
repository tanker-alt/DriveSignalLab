# 800 m中心距地图

共7张图，目录名沿用原分支命名；配置与报告内名称保留测试时原值。CARLA1.0直接加载无需美化包，见 [使用说明](../../README.md)。

|地图|测试环境|验证报告|
|---|---|---|
|[cross_1x6](cross_1x6/README.md)|CARLA 1.0 Linux / Python 3.12|[报告](cross_1x6/server_acceptance/report.json)|
|[cross_3x3](cross_3x3/README.md)|Windows CARLA 0.9.15 (2026-12-11); not included in 2026-12-15 CARLA 1.0 batch|[报告](cross_3x3/local_acceptance/continuous_drive_validation.json)|
|[heterogeneous_1x6](heterogeneous_1x6/README.md)|CARLA 1.0 Linux / Python 3.12|[报告](heterogeneous_1x6/server_acceptance/report.json)|
|[heterogeneous_3x3](heterogeneous_3x3/README.md)|CARLA 1.0 Linux / Python 3.12|[报告](heterogeneous_3x3/server_acceptance/report.json)|
|[heterogeneous_3x3_roundabout](heterogeneous_3x3_roundabout/README.md)|CARLA 1.0 Linux / Python 3.12|[报告](heterogeneous_3x3_roundabout/server_acceptance/report.json)|
|[t_1x6](t_1x6/README.md)|CARLA 1.0 Linux / Python 3.12|[报告](t_1x6/server_acceptance/report.json)|
|[t_3x3](t_3x3/README.md)|CARLA 1.0 Linux / Python 3.12|[报告](t_3x3/server_acceptance/report.json)|

6张图有服务器CARLA1.0完整驾驶资料；纯四岔3×3有本地0.9.15验收资料。两种环境的验收独立记录。所有图保留原始OpenDRIVE字节，未修改几何或灯绑定来匹配新目录名称。
