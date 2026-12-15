# 历史美化包（CARLA 0.9.15）

**CARLA 1.0 环境下无需再使用本美化包。** 直接运行原生入口：

```bash
python maps/load_map.py maps/MapDataset/500/heterogeneous_3x3 --port 2000
```

本目录仅保留旧版复现所需的源码，要求CARLA服务器与Python API均为0.9.15（原环境Python3.7）。它引用CARLA安装中已有资产，不包含商业资产二进制。

旧版0.9.15复现命令（从仓库根目录执行）：

```bash
python maps/beautification/view.py maps/MapDataset/350/cross3 --no-photos
python maps/beautification/view.py maps/MapDataset/350/heterogeneous_3x3 --no-photos
```

加载会替换CARLA世界；应先结束当前实验。旧入口单路口默认完整美化，多路口默认简单美化，灯杆遵循旧版已验收灯体位置。

CARLA1.0信号灯模型接口已变化，旧灯杆模块不能直接使用；原生场景与旧v9外观也不同。无需美化包不代表两者外观一致，详细边界见 [地图说明](../README.md)。源码维护在 `toolkit/map-toolkit-2026-11-02` 分支。
