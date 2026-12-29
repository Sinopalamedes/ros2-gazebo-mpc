# 离线地图与候选路径校验示例

两个文件均为人工合成数据，不是实际P1/Gazebo地图或已验证车辆尺寸。curve.json含一条手工生成的直线—半径2m弧线—直线路径；blocked-curve.json给同一路径增加障碍墙。程序不自动搜索替代路线、不下发P1，也不修改当前执行演示。

在feedback-agent项目根目录：

```powershell
python -m feedback_agent.planning.check --input examples/planning/curve.json
python -m feedback_agent.planning.check --input examples/planning/blocked-curve.json
```

预期分别为status=valid（退出0）和reason=COLLISION（退出1）。非法输入退出2。可加`--output runs/curve-check.json`，文件必须不存在；输出存在时不覆盖。

## 内部输入契约

- 顶层p2-path-check-0.1包含map、vehicle、start_pose、goal_xy_m、poses，未知字段拒绝。
- 地图p2-grid-0.1：world坐标、米，轴对齐原点origin_xy_m，单元分辨率resolution_m；cells[row][column]中row=0对应最小Y，column=0对应最小X。0空闲、1占用、-1未知。不是ROS OccupancyGrid编码；100等值需未来显式适配，当前拒绝。
- 地图外与未知区域不可通行，接触占用单元/外边界也拒绝。不支持旋转地图、动态障碍或概率自由阈值。
- 车辆p2-vehicle-geometry-0.1：world下rear_axle参考点；矩形前伸front_m、后伸rear_m、半宽half_width_m、额外跟踪裕量tracking_margin_m、最小转弯半径minimum_turning_radius_m及来源source必须显式提供。来源说明不代表程序已核实部署尺寸。
- poses是[x_m,y_m,yaw_rad]数组，2..2048点；起始位姿/终点位置须与请求一致。没有终点航向成功承诺，不输出速度/时间轨迹。

## 检查范围

检查前向段、中点航向一致性（0.05rad）、相邻段名义弧曲率及角度采样（相邻yaw变化不超过0.1rad）。这只是候选几何筛选，不能证明完整连续非完整约束轨迹或P1跟踪质量。

位置线性/最短yaw插值；每个小区间按平移与旋转位移上界扩张足迹，SAT检查占用栅格，避免只检查端点。固定裕量/保守扩张可能误拒绝狭窄可行路径，不能因此在失败后静默减小。安全结论只适用于这种插值和用户给定矩形/裕量，不覆盖控制误差、传感器误差或动态障碍。

默认最多2s校验预算、20000足迹采样、2000000单元检查；超限返回VALIDATION_BUDGET_EXCEEDED，不放行。OS调度不是硬实时保证。输出绑定地图/车辆revision与内容hash，execution_authorized始终false。后续规划器产物仍须版本/实际起点复核、部署几何与P1全程跟踪验证。
