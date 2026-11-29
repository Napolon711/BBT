# BBT — 哨兵保底决策

ROS 2 Jazzy 工作区，包含规则决策及现有执行、桥接代码。

设计以 [BBT 完整设计方案](docs/decision-logic.md) 为总纲，另含四份从 27BT-UC 改编、从属总纲的基线设计文档：[电控线协议与 A 裁判执行器](docs/communication-design.md)、[坐标管线](docs/coordinate-pipeline.md)、[B 导航执行器](docs/navigation-executor.md)、[D 调用 A/B/C 的边界](docs/decision-executor-contract.md)。方案以 BBT 决策逻辑和 27BT-UC 的 B 导航执行器设计为依据；源码和运行配置未修改。

## 构建与验证

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rm2027_interfaces ros2_libxr bbt_decide
source install/setup.bash
colcon test --packages-select bbt_decide ros2_libxr
colcon test-result --verbose
```

以上命令仅用于构建和测试存量代码，不构成执行器或桥接接口约束，也不表示重新设计已实施或完成实车验收。
