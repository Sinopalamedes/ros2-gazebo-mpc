# 会停，会绕，也会安全到达 · ROS 2 + Gazebo + MPC

面向自动驾驶小车的作品集 Demo：**用真实 Gazebo + ROS 2 实验数据，回放一次完整的四段障碍绕行任务。** 不是只有“沿着一条线走”，而是把安全接近、停车确认、低速绕行、终点到达与执行保护做成可验证闭环。

[![Demo preview](docs/preview.png)](https://sinopalamedes.github.io/01-ros2-gazebo-mpc-showcase/)

**在线交互演示：** <https://sinopalamedes.github.io/01-ros2-gazebo-mpc-showcase/>

打开即可播放、暂停、拖动时间轴、跳转四个动作阶段，查看参考路径、实际轨迹、已知障碍、速度跟随、横向误差、转向指令，以及同轮真实控制台录屏。

## 这是什么

项目 01 是自动驾驶小车的 **ROS 2 + Gazebo + Nav2 + MPC** 工程。当前已验证主线是 ROS 2 Jazzy + Gazebo Sim 8.15 的受控执行基线；Nav2 整链与 MPC 的 `nav2_core` 适配仍为下一阶段。

本 Demo 展示其中证据最完整的一次真实障碍决策闭环：

- 已知静态 0.6 m 箱体、LIMO 近似阿克曼小车、A* / Hybrid A*、有限候选 MPC；
- 系统先接近障碍前的安全停车点，再读取同实例真实 LiDAR，确认后选择可行绕行；
- 任务拆成四段独立动作，每段完成后才核验检查点，再进入下一段；
- 全过程记录 P1 控制遥测、观测反馈、动作身份、终态与清理结果。

> **演示形态说明**：受 300 MB 附件限制，本 Demo 不携带 ROS/Gazebo 运行时，也不是实时仿真；它运行的是**真实实验数据的离线交互回放**。页面还包含同轮真实控制台连续录屏，源码与测试在 `source/`。

## Demo 里有什么

- 四段任务跳转：安全接近 → 低速绕行 → 回归道路 → 终点到达；
- 俯视轨迹：路廊、四段参考路径、实测轨迹、已知静态障碍、四个检查点与车辆朝向；
- 遥测面板：速度、目标速度、横向误差、转向、求解耗时、控制往返与当前阶段进度；
- 三张信号图：速度跟踪、横向误差、转向指令；
- 真实控制台连续录屏（同轮完整运行，不是拼接触环）；
- 同轮验证的四种安全结局：允许绕行、保守停车、无可行绕行停车、运动中取消。

## 关键结果

| 指标 | 结果 | 口径 |
|---|---:|---|
| 横向跟踪 RMS | **1.66 cm** | P1 报告，1,102 个有效跟踪样本 |
| 最大横向偏差 | **2.70 cm** | 全程峰值，固定 10 cm 上限内 |
| 最大控制往返 | **41.9 ms** | 低于 80 ms 预算；命令在超期时不会放行 |
| 最大求解耗时 | **28.14 ms** | P1 单次 MPC 求解最大耗时 |
| 终点距离 | **7.23 cm** | 到达并停稳后的实测位置偏差 |
| 分段动作 | **4 / 4** | 每段 `succeeded` 并完成检查点核验 |
| 观测拒绝 | **0** | P1 报告 `rejected_observations = 0` |

本次运行中保护器累计接受 2,001 条控制命令、0 条无效命令、`expired=false`。存在 33 次保护超时记录，因此不把它表述为“零超时”或“硬实时”；最终任务的安全到达、停稳与四段核验均已通过。

同轮四类实际行为是本项目安全闭环的核心：

| 场景/策略 | 终态 | 说明 |
|---|---|---|
| 允许静态绕行 | `completed / GOAL_VERIFIED` | 四段完成并到达停稳 |
| 保守停车 | `failed / OBSTACLE_POLICY_STOP` | 未到原终点，但主动安全停车并停稳 |
| 全路封堵，无合法绕行 | `failed / OBSTACLE_NO_VALID_DETOUR` | 不穿越障碍，保持停车 |
| 安全接近过程中取消 | `cancelled / CANCELLED` | 取消后未续行绕行，核验停稳 |

这里的 `failed` 是“没到达原目标”，不是软件崩溃；后三种主动停车/取消属于预期安全行为。

## 作品描述（可用于投递）

> 项目 01：面向自动驾驶小车的 ROS 2 + Gazebo + MPC 导航控制平台。基于 LIMO 阿克曼小车和真实传感器反馈，实现分层车辆执行、有限候选 MPC 与 Stanley 路径跟踪、独立执行保护、任务取消/超时停车和可追溯实验证据。已在真实 Gazebo 中完成九场景三轮 27/27 稳定性验收，以及“安全接近—停车确认—低速绕行—回归道路—终点到达”的四段障碍决策闭环；本次运行横向跟踪 RMS 1.66 cm、最大横向偏差 2.70 cm、最大控制往返 41.9 ms，并保留保守停车、封堵停车、运行取消等安全终态。下一阶段将接入 Nav2 规划/定位整链与 `nav2_core` 控制器适配。当前成果为仿真验证。

## 仓库结构

```text
docs/                     # GitHub Pages 交互 Demo（离线也可直接打开 docs/index.html）
  index.html
  assets/app.css
  assets/app.js
  data/demo-data.js       # 从真实 P1 trajectory.jsonl 提取的遥测
  media/console-demo.mp4  # 同轮真实控制台连续录屏
  media/console-final.png # 录屏海报 / 同轮最终页面
  RESULTS.md              # 更完整的实验口径与边界
source/
  vehicle-execution/      # 控制、执行、ROS、观测、C++ 原型、配置
  feedback-agent/         # P2 规划、监督、控制台与测试
README.md
```

## 本地运行

**Windows：** 双击 `start-demo.bat`。  
**macOS / Linux：** 运行 `bash start-demo.sh`。  
**任何系统：** 直接用现代浏览器打开 [`docs/index.html`](docs/index.html)。

页面无需网络、CDN、Python、ROS、Gazebo 或任何安装；所有数据、样式、脚本与录屏均在本地。

## 数据来源

- 原项目：`01-ros2-gazebo-mpc`；当前验证环境：WSL Ubuntu / ROS 2 Jazzy / Gazebo Sim 8.15 / Python 3.12.3（当轮）
- 真实 P1 run_id：`1b4f8eba0286488492bf66fc95ecc23d`
- 真实 P2 task_id：`1a3105bf8a5c4aa5a45fa3eaa97e5a08`
- 场景：`karlsruhe-road-obstacle`（已知静态箱体 0.6 m；不是在线感知建图）
- 回放控制窗口：2.65–123.45 s，共 1,209 个 P1 控制样本（10 Hz）；截取到第四段动作成功。P1 原始完整轨迹还包含后续停车保持窗口。
- 数据字段：控制时间、世界位姿、yaw、速度、目标速度、加速度/转向指令、实际转角、横向/航向误差、求解耗时、控制往返、阶段索引；仅做字段筛选与统一小数位处理，不改动趋势或参数。

## 边界与未验证

- 此 Demo 的障碍是**已知静态场景**。LiDAR 在安全停车点确认真实回波与距离，不是连续未知障碍感知、动态避障或任意地图的自主探索。
- 已有 MPC/Stanley 与项目内规划代码是 ROS 2/Gazebo 基线；**Nav2 整链未接入**，不能把本页描述为 Nav2 已完成。
- 实车部署未验收；复杂交通、动态道路与通用障碍没有验证。
- 源码快照不包含 `.venv`、ROS/Gazebo 运行时、原始完整 reports/runs、大体积媒体与第三方上游副本；项目 01 的上游依赖包括 [ROS 2](https://docs.ros.org/)、[Gazebo](https://gazebosim.org/)、[ros_gz](https://github.com/gazebosim/ros_gz)、[Nav2](https://github.com/ros-navigation/navigation2) 与 AgileX LIMO 来源。

