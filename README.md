# DriveSignalLab — maps 分支

本分支提供实验地图、配置、俯视图、验收路线和验证材料。地图按目录归档，名称在各间距目录内沿用：

- [350：原有10张地图归档](maps/MapDataset/350/README.md)
- [500：7种500 m中心距路网](maps/MapDataset/500/README.md)
- [800：7种800 m中心距路网](maps/MapDataset/800/README.md)

**CARLA 1.0 环境下无需再使用美化包。** 使用与服务器匹配的 CARLA Python API，直接加载 `map.xodr`，由 CARLA 原生生成并渲染道路与场景。

```bash
python maps/load_map.py maps/MapDataset/500/heterogeneous_3x3 --port 2000
```

完整使用方法、目录结构和验收边界见 [maps/README.md](maps/README.md)；逐图结果见 [本次同步与验证报告](maps/reports/SPACING_VALIDATION_20261215.md)。

2026-12-15服务器CARLA1.0批次：12/12图完成加载、原生信号ID/车道绑定、静态转向/双向接缝检查及跨全部路口的单车物理驾驶，累计54.13 km、零碰撞。另两张纯四岔3×3地图保留2026-12-11本地CARLA0.9.15验收资料，未计入上述12图。旧版10图保留原验收记录。

`350` 是原地图的归档分类，旧文件原样保留，并非每张旧图中心距都恰为350 m。CARLA1.0原生外观与旧v9美化外观不同；道路贯通测试不等同于外观一致性、信号相位安全或0.80档车流容量验收。

地图生成器与开发工具在 [toolkit分支](https://github.com/tanker-alt/DriveSignalLab/tree/toolkit/map-toolkit-2026-11-02/map_toolkit) 维护。本分支不包含CARLA/RoadRunner商业资产、虚拟环境或模型权重。
