# 350：原有地图归档

本目录原样保存本分支调整前的10张地图及发布索引；698个原有文件逐字节一致。`350` 是归档分类，未对原地图重新缩放，不能将目录名直接当作实测中心距。

|地图|配置spacing_m|是否多路口|
|---|---:|---|
|[cross3](cross3/)|350.0|否，相邻中心距不适用|
|[cross_1x6](cross_1x6/)|344|是|
|[cross_3x3](cross_3x3/)|350.0|是|
|[heterogeneous_1x6](heterogeneous_1x6/)|500|是|
|[heterogeneous_3x3](heterogeneous_3x3/)|500|是|
|[heterogeneous_3x3_roundabout](heterogeneous_3x3_roundabout/)|500|是|
|[roundabout4_8groups](roundabout4_8groups/)|348|否，相邻中心距不适用|
|[t_1x6](t_1x6/)|300|是|
|[t_3x3](t_3x3/)|300|是|
|[t_north](t_north/)|300|否，相邻中心距不适用|

原有相机、灯色和信号几何资料来自旧CARLA0.9.15环境；迁移目录并未重新在CARLA1.0验收这些旧图。旧版报告中的map名称依旧有效，路径前缀改为 `maps/MapDataset/350/`。CARLA1.0的原生加载无需美化包；用法见 [地图说明](../../README.md)。
