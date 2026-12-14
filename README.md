# BBT — 哨兵保底决策

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

ROS 2 Jazzy 工作区，包含规则决策及现有执行、桥接代码。

设计以 [BBT 完整设计方案](docs/decision-logic.md) 为总纲，另含四份从 27BT-UC 改编、从属总纲的基线设计文档：[电控线协议与 A 裁判执行器](docs/communication-design.md)、[坐标管线](docs/coordinate-pipeline.md)、[B 导航执行器](docs/navigation-executor.md)、[D 调用 A/B/C 的边界](docs/decision-executor-contract.md)。`rm2027_interfaces`、`ros2_libxr`、A/C 执行器及 D/B 节点已按设计文档和 `27BT_UC` 现行通信接口完成对齐（UL 与神秘地图点表待填，实车联合验收待完成）。

## 构建与验证

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rm2027_interfaces ros2_libxr bbt_decide
source install/setup.bash
colcon test --packages-select bbt_decide ros2_libxr
colcon test-result --verbose
```

以上命令用于构建并运行 `bbt_decide` 与 `ros2_libxr` 的单元测试及 ROS 2 集成测试；实车联合验收仍需按 [电控联合验收清单](docs/communication-design.md#电控联合验收清单) 现场核对。
