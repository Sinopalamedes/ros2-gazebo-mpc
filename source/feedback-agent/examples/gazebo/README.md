# Gazebo 固定回归入口

在 Ubuntu/WSL 中，从 `feedback-agent` 目录运行；需要现有 ROS Jazzy、Gazebo、P1 相邻源码。无需安装新增 Python 包。

```bash
python3 -m feedback_agent.demo.gazebo --output reports/my-gazebo-regression --repeats 2
```

PowerShell 可直接执行：

```powershell
wsl -d Ubuntu -- bash -lc 'cd /mnt/d/CyberLeo/Automatic-agent/vehicle-agent-proposals/feedback-agent && python3 -m feedback_agent.demo.gazebo --output reports/my-gazebo-regression --repeats 2'
```

每次使用新的输出目录；已有目录拒绝覆盖。`--scenario left-curve --repeats 1 --gui` 使用同一执行链打开 Gazebo/RViz；GUI 模式启动就绪后自动执行，不是交互控制台。默认无 GUI，便于批量回归。`--domain 146` 可显式选择隔离 ROS 域；同域已被占用则拒绝，不停止其他实例。串行执行，最多 10 次重复；一次失败仍保留并执行其余案例。

`--gui --rviz-config /绝对路径/overview.rviz` 可选择已有RViz显示配置，复制到本次runtime/overview.rviz保存；不影响模型/控制。录像使用的完整路线视图见 `reports/gazebo-regression-20261028/video-diagnostic/overview.rviz`，仅为显示证据，正式入口本身不依赖报告文件。

| 固定场景 | 实际环境 | 预期 |
|---|---|---|
| straight | 1 ms 仿真步长，空旷地面，[8,0] | 到达并停稳 |
| left-curve | 1 ms，空旷地面，[8,3] | 到达并停稳 |
| right-curve | 1 ms，空旷地面，[8,-3] | 到达并停稳 |
| fine-step | 0.5 ms，空旷地面，[8,3] | 到达并停稳 |
| occupied-goal | 1 ms，真实 barrier 障碍，[2.5,0] 位于障碍内 | 规划拒绝，不受理运动，持续停稳 |

固定输入与门槛见 [suite.json](suite.json)。显式使用 P1 已有 `baseline-envelope.json`、速度上限 1 m/s、位置容差 0.1 m、Python 控制/保护；不改变 P1 默认模式。初始位置为仿真原点；规划仍读取实际有效观测。终点 yaw 不受约束。地图来自本轮生成世界的已审查 ground/barrier 几何，障碍栅格保守覆盖，不是感知地图；未知世界几何拒绝运行。本轮不测试障碍绕行、动态避障、起点误差、断连保护或自动恢复。

开发回归门槛：P1 报告的动作窗口跟踪 RMS ≤0.05 m、最大偏差 ≤0.10 m、终点距离 ≤0.10 m，停稳核验、离线足迹回放清晰、自建进程清理；同场景两次终点距离差 ≤0.05 m。门槛在运行前保存，不依据结果放宽。这里沿用 P1 报告口径，并非纯横向误差新定义；末端距离可能影响报告的跟踪最大值。它们是本切片工程门槛，不替代 FPD 全部验收。

结果目录：

运动下发前，命令/清理/独立观察三个HTTP工作进程分别执行只读health并核对同一run/episode/backend/version；任一失败即不派发并关闭已创建的自身进程。`channels-ready.json`保存就绪证据，`task-result.json`保存原始任务结果；录像后补充查询失败仅记独立错误文件，不覆盖任务结论。这是启动就绪检查，不是ROS远端租约或重连授权。

- `suite-snapshot.json`：运行前冻结案例及重复次数。
- 每个案例的 `scenario.json / launch-command.json / profile.json / inputs.json / plan.json`：输入、世界、模型、源码、配置和身份。
- `trace.jsonl`、`p1-runs/`：真实请求/状态与 P1 原始执行证据。
- `result.json`：任务结果、停车与清理；`assessment.json`：独立质量门槛。
- `progress.json / summary.json`：逐次结果和重复性统计；CLI 非零退出表示有失败。单次通过不声明重复性。

物理引擎和调度可能带来小幅差异，不承诺逐点/逐字节相同。当前 ROS 使用原 0.1 HTTP，有监督隔离运行；受保护数学会话的租约/栅栏尚未接入 ROS，不能据此宣称失联安全已完成。
