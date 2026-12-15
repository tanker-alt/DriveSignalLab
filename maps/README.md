# 实验地图与使用说明

## CARLA 1.0：直接加载，无需美化包

**在CARLA 1.0环境下无需再使用 `maps/beautification/` 美化包。** 直接将所选地图的OpenDRIVE文本传给 `client.generate_opendrive_world()`，使用CARLA原生道路与场景渲染。本分支提供独立入口 `maps/load_map.py`，它不导入或执行美化模块。

启动一个空闲的CARLA实例，并安装与服务器版本匹配的Python API（本次服务器为CARLA1.0、Python3.12）。从仓库根目录执行：

```bash
python maps/load_map.py maps/MapDataset/500/heterogeneous_3x3 --host 127.0.0.1 --port 2000
python maps/load_map.py maps/MapDataset/800/t_1x6 --port 2000
```

脚本核对地图SHA-256、现有拓扑报告、加载后的地图字节以及原生信号灯ID/受控车道。它拒绝替换同步模式或存在车辆、行人、传感器的活动世界。加载成功只表示加载和绑定检查通过，不代表又完成了一次驾驶验收。

需要新的真实俯视图时，在开启渲染的实例上加 `--photos`（额外需要Pillow），结果写为地图目录内的 `runtime_overview.png`：

```bash
python maps/load_map.py maps/MapDataset/500/heterogeneous_3x3 --port 2000 --photos
```

相机出图使用该客户端单独控制同步时钟，并在结束后恢复设置、销毁相机。不要在 `nullRHI` 实例上使用RGB相机。已有真实俯视图和跟车片段见各地图README，无需重新拍摄即可查看。

## 目录与命名

```text
maps/
  MapDataset/
    350/                  原版10图，含原有路线/发布索引
    500/                  7种500 m中心距路网
    800/                  7种800 m中心距路网
  load_map.py              CARLA原生加载入口，不依赖美化包
  reports/                历史验收和本次同步验证资料
  beautification/         仅用于旧CARLA0.9.15复现
```

|路网|500 m|800 m|
|---|---|---|
|1×6四岔|[cross_1x6](MapDataset/500/cross_1x6/README.md)|[cross_1x6](MapDataset/800/cross_1x6/README.md)|
|3×3四岔|[cross_3x3](MapDataset/500/cross_3x3/README.md)|[cross_3x3](MapDataset/800/cross_3x3/README.md)|
|1×6三岔|[t_1x6](MapDataset/500/t_1x6/README.md)|[t_1x6](MapDataset/800/t_1x6/README.md)|
|3×3三岔|[t_3x3](MapDataset/500/t_3x3/README.md)|[t_3x3](MapDataset/800/t_3x3/README.md)|
|1×6混合|[heterogeneous_1x6](MapDataset/500/heterogeneous_1x6/README.md)|[heterogeneous_1x6](MapDataset/800/heterogeneous_1x6/README.md)|
|3×3混合|[heterogeneous_3x3](MapDataset/500/heterogeneous_3x3/README.md)|[heterogeneous_3x3](MapDataset/800/heterogeneous_3x3/README.md)|
|3×3含环岛|[heterogeneous_3x3_roundabout](MapDataset/500/heterogeneous_3x3_roundabout/README.md)|[heterogeneous_3x3_roundabout](MapDataset/800/heterogeneous_3x3_roundabout/README.md)|

目录名沿用旧分支命名，`heterogeneous_*` 对应本地测试时的 `mixed_*` / `ring_*`。新图不在目录名重复添加间距；测试时的配置名、XODR内部名称、报告名称及地图字节保留原值，映射见 [同步清单](reports/spacing_publication_20261215.json)。

`350` 按要求归档原有全部地图，不重新生成或修改旧几何；原版698个文件逐字节保留。原版网络实际间距有344、350、500 m等差异，单路口也没有相邻路口中心距。详见 [350目录说明](MapDataset/350/README.md)，实验请读取配置中的真实间距。

## 验证结果与适用范围

2026-12-15 Linux CARLA1.0 / Python3.12 / Epic离屏渲染批次覆盖12张新图：1×6三岔/四岔/混合和3×3三岔/混合/含环岛，各500、800 m。均通过加载、原生信号ID与车道绑定、允许转向、双向接缝/渐变段及完整连续驾驶，累计54.13 km、零碰撞，每图最大跟踪误差0.500～0.760 m（门限<2 m）。每图跨全部实际路口，环岛包含完整绕行，无传送或重生。

两个 `cross_3x3` 扩展图在2026-12-11本地Windows CARLA0.9.15验收通过，保留在 `local_acceptance/`，未计入CARLA1.0的12图通过数。旧 `350` 资料来自原版0.9.15验收，不将其重新标为1.0通过。

12图的 `server_acceptance/` 包含驾驶/信号/拓扑报告、完整路线与轨迹、真实 `overview.png`、逐路口照片和 `follow_clip.gif`。GIF为首个路口约12仿真秒（30帧、2.5 fps），在完整路线验收后单独补录，详见 `clip_capture_report.json`。`schematic.png` 为几何示意图。另两张图的真实图像和驾驶资料位于 `local_acceptance/`。

CARLA1.0原生草木、标线、可见灯头/灯杆与v9简单美化外观不同。旧灯杆模块假定每灯1个灯体，CARLA1.0返回7个，不能直接沿用该模块；本次测试使用原生场景。**无需美化包表示加载与原生渲染不依赖它，不表示已复现旧v9外观或完成灯头可见性验收。** 用户最终目视验收尚未完成。

驾驶使用单辆启用物理的车辆、全绿灯和跟车相机；不代表信号相位安全、交通容量或0.80档车流实验通过。更换间距后需重建需求路线、核算储车容量和信号方案引用，不能复用旧坐标路线。完整结果和历史记录范围见 [验证说明](reports/SPACING_VALIDATION_20261215.md)。

旧版美化和车载相机验收资料仍保留，0.9.15复现入口见 [beautification/README.md](beautification/README.md)。生成器、开发工具和路线适配器在 [toolkit分支](https://github.com/tanker-alt/DriveSignalLab/tree/toolkit/map-toolkit-2026-11-02/map_toolkit) 维护；本分支只发布地图、使用入口、验证报告及精选证据，不发布商业二进制资产或虚拟环境。
