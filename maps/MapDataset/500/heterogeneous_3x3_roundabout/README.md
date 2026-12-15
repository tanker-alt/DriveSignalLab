# heterogeneous_3x3_roundabout — 500 m

测试环境：CARLA 1.0 Linux / Python 3.12。

OpenDRIVE SHA-256：`741b799465b51930376b2a559f7966cde31648177c6577b6b3deb4e24653526e`。目录名沿用旧分支名称；配置、XODR 内部名称和报告中的 `ring_3x3_spacing500` 保留测试时原值，以便追溯，地图字节未修改。

[验证报告](server_acceptance/report.json) · [实际渲染俯视图](server_acceptance/overview.png)

[跟车片段](server_acceptance/follow_clip.gif) · [几何俯视图](schematic.png)

CARLA 1.0 直接加载，无需美化包。原生渲染外观与v9美化外观不同。逐图目录保留完整轨迹、路口截图和单独补录报告。

测试为全绿灯单车物理贯通，不代表信号相位安全、0.80档车流容量或用户最终目视验收通过。
