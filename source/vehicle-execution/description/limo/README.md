# LIMO Harmonic车型来源与适配

上游为AgileX官方limo_ros2的humble分支，固定commit为dcc5a8637f83236ed6778af86ad826e46a20cd92。保留limo_car的原始车体/轮胎DAE、package.xml和阿克曼描述文件。包清单声明Apache-2.0，逐文件SHA-256记录于每次展开产生的model-profile.json。上游未在仓库根提供统一LICENSE文件，第三方资产的许可链仍需在对外分发前进一步核对。[官方源码](https://github.com/agilexrobotics/limo_ros2/tree/dcc5a8637f83236ed6778af86ad826e46a20cd92/limo_car)

本地scripts/limo_model.py将官方网格适配到现有Gazebo Harmonic阿克曼关节树，使用同一受保护执行入口。模型采用官方仿真描述中的0.2m轴距、0.14m轮距和0.045m轮半径。手册列出的轮距为0.175m，与仿真描述有差异，本轮按仿真描述验证。轴距/转向约束写入control-config.json，P2碰撞包络从展开的URDF及轮胎扫掠导出。

总质量4.8kg参考官方规格，其中车体2.7kg、四轮合计2kg、转向节合计0.1kg为本地质量分配。惯性用长方体/圆柱几何近似，车体碰撞包络也采用本地简化，实物惯性和轮胎参数尚未标定。转角上限约0.464rad，对应约0.4m最小转弯半径。外观中的传感器部件来自网格，激光、相机和IMU消息尚未集成。[官方手册](https://github.com/agilexrobotics/limo_ros2_doc/blob/master/LIMO-ROS2-humble%28EN%29.md)

P1独立启动通过 `scripts/run_gazebo.sh --vehicle-model limo` 显式选用，默认demo参数兼容；项目01默认控制台的owned provider选用LIMO。具体命令、验收及限制见[本轮报告](../../../feedback-agent/reports/limo-integration-20261118/README.md)。

2026-11-19新增Gazebo gpu_lidar，360束、8m量程、2Hz仿真扫描，挂载在chassis的x=0.1m、z=0.3m，发布/vehicle/scan及chassis→limo_lidar静态TF。控制台在已检查的接近段停车后消费同实例、有效时刻的激光摘要，决定绕行或保持停止。2Hz用于当前静态场景停稳决策，绕行几何沿已知同源地图检查。相机/IMU消息、地图感知构建及动态目标跟踪仍待后续。[本轮报告](../../../feedback-agent/reports/obstacle-decision-20261119/README.md)。
