# 地图与可重复样例

`karlsruhe.osm`来自Lanelet2官方`lanelet2_maps/res/mapping_example.osm`，坐标位于Karlsruhe。原文件、来源/时间/SHA256、仓库许可分别保存在`.source.json`和`LANELET2-LICENSE.txt`。它是地理坐标下的官方车道样例，不保证现时路况、测绘精度或完整交通规则。本项目未调用完整Lanelet2库，只解析明确one_way=yes、subtype=road的前后连接：当前246节点、228有向车道边。几何交叉不产生虚假路口，不开放变道关系。

`karlsruhe-route.json`固定车道内部起点至下一段终点；控制台可载入。`preview-vehicle.json`来自现有URDF保守包络和1m轴距/0.5rad转向配置，仅离线示例；连接P1时优先使用当次核对包络。不得以离线示例声明部署能力。

刷新地图必须新修订目录，原文件不覆盖：`python examples/maps/fetch_lanelet.py --output reports/map-revision-new`。产品使用冻结文件，不在线查询公共服务或下载瓦片。

`munich-courtyard.osm`及来源文件是OSM负样本，无highway对象，解析器拒绝空图。数据按OSM贡献者/ODbL署名，见source.json及[OSM许可](https://www.openstreetmap.org/copyright)。一般OSM解析器保留，但本次公共API响应超限、Overpass TLS/超时，没有可用Munich道路产品地图，不能声称已接入。`fetch_osm.py`只是显式实验脚本，不是产品依赖。

城市路由/12m局部走廊仅离线预览，没有到当前Gazebo的已验证坐标变换和同源世界，因此禁止下发。局部走廊按选中车道多边形角点/中心近似栅格化，不是精确连续边界或交通合法性保证。核对过的Gazebo栅格地图才允许P1实际执行。
