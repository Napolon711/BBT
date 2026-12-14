# D 调用 A、B、C 的边界（BBT 适配版）

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

整理日期：2026-11-29。本文由 27BT-UC《决策如何调用 A、B、C》按 BBT 设计要求改编，从属于 [decision-logic.md](decision-logic.md)：D 的决策业务（买什么、去哪、瞄谁）完全以该文第 2 节为准，本文只说明 D 侧的调用机制、意图生命周期和重建边界。消息字段以 [decision-logic.md](decision-logic.md) 第 5.4 节与 [communication-design.md](communication-design.md) 为准。本文是设计要求，不表示 BBT 已按此实现。

## 1. 调用层次

D 运行决策树（默认 20 Hz），只经 ROS 接口调用 A、B、C：A/B/C 的请求队列、命令重发、导航执行和反馈推进都归执行器持有，D 不共享它们的内存状态。D 的树重建不重建 A/B/C 执行器。

D 侧持有跨树长期存在的客户端对象：裁判意图客户端（分配 `request_id`、暂存与结果关联）、导航客户端（goal 去重、替换与代数隔离）、自瞄意图客户端（四字段去重）。树重建保留这些客户端及其在途状态；"重建"只替换决策树与局部数据。

## 2. 调用 A：采购与姿态

- 触发条件按 [decision-logic.md](decision-logic.md) 第 2.5 节（买弹/回血阈值、金币门槛、脱战判定、10 秒节拍、地图 `resources.monitor_ammo`/`resources.remote_ammo` 开关）。金币/脱战等合法性由 D 核对，客户端只返回是否接受排入。
- D 生成 `request_id`（进程内递增，树重建不复用，不下传桥），经 `/referee/intent` 提交单项请求；A 的槽位队列、目标冻结、发送节奏与结果判定见 [communication-design.md](communication-design.md)。
- D 侧客户端每槽（ammo/hp/posture）本地最多保留一笔在途请求；A 侧是三槽 FIFO，不因 A 能排队就连发同槽请求。
- 结果按 `request_id + operation` 关联，经 `/referee/result` 读取；SUCCEEDED 表示裁判回读达到请求目标，FAILED 含参数不可表达或 1.1 秒窗口未达到。结果不是读一次就消费的事件队列——D 须记录已处理项，明确何时允许新请求；FAILED 后如需再请求必须用新编号。
- 提交失败（A 未就绪、非法参数）不阻塞决策 tick，不能把"已入队"当作购买成功。
- 意图在拿到 A 的终态结果前按 100 ms 间隔幂等补发同一 `request_id`（对齐 `27BT_UC`）：发布端的订阅者计数只证明 DDS 匹配、不证明 A 收到，A 对同编号同载荷幂等（见 communication-design.md）。客户端长期持有在途意图，树重建不清除；比赛结束（`game_progress != 4`）时客户端清空在途意图与本地槽。
- 复活：A 的 `RefereeIntent.operation` 没有 REVIVE，也没有其他已定复活命令路径；D 的复活触发条件不得映射成 REMOTE_HP 或其他现有操作（[decision-logic.md](decision-logic.md) 第 15.11 条）。

## 3. 调用 B：目标点与路线

- D 提交最终点 ID 与有序途经点 ID（`route_point_ids`）；当前 BBT 决策只产生最终战略点，发送空数组，不发送负 ID 或停车值。
- 相同最终点和相同途经点数组：长期客户端去重，不逐帧创建 Action；已成功目标不自动重发。
- 更换点或途经点数组：取消 D 自己提交的旧 goal，提交新 goal；旧回调用内部代数隔离。
- B 的 Action 服务尚未就绪：本地保留目标，下一次提交继续尝试。
- 非法点 ID 在 B 接受阶段 REJECT：BBT 的点 ID 来自所选点表中带用途的点，出现非法 ID 属配置错误；D 不自动重发该目标（27BT-UC 基线），修正点表后由换目标逻辑重新提交。
- 人工占用或当前洞/起伏未完成：B 保留最新决策目标，D 的等待逻辑保持 RUNNING，不把人工到点当决策成功。
- B 到达最终决策点：Action SUCCEEDED，D 的等待逻辑由 RUNNING 转 SUCCESS。
- D 读 `/navigation_executor/phase`；phase 2（过洞）用于抑制开火意图（[decision-logic.md](decision-logic.md) 第 9 节）。D 不接管折叠、洞内阶段或底层速度。

## 4. 调用 C：自瞄意图

- D 侧长期自瞄客户端按 `(target_type, target_id, fire, free_fire)` 四字段去重；内容变化时由客户端分配新 `request_id` 并发布完整 `AimCommand` 到 `/aim_executor/intent`，相同内容不重复建立新意图。
- 未发现 C 订阅者或未收到 `/aim_executor/result` 回执前，D 侧 `AimClient` 按 100 ms 间隔幂等补发同一 `request_id`，收到匹配回执后停止重发；C 收到已终态的重复 `request_id` 时补发一次回执（对齐 A 与 `27BT_UC`）；C 的 20 ms 重发、回执匹配与停止规则见 [decision-logic.md](decision-logic.md) 第 3.3 节。
- 回执只表示自瞄收到命令；D 不把 `/aim_executor/result` 当作命中、击杀或任务完成判据。
- D 按 [decision-logic.md](decision-logic.md) 第 2.6 节设置 `target_type/target_id` 与开火意图（路上及巡逻/回家自由开火、过洞 phase 2 禁火、到达前哨点优先打前哨且累计受伤 +120 切回自由开火）；前哨以外的指定目标用法未定义（第 15.8 条），不得从 `/referee/state` 的敌方位置字段自行推导。

## 5. 重建、待机与停止的边界

| 场景 | A | B | C |
| --- | --- | --- | --- |
| 仅 halt/重建 D 树 | 已发布请求继续；D 侧客户端长期持有未获终态的意图并持续重发，重建不丢弃；终态结果只用于释放本地槽 | 导航及当前洞/起伏继续，长期导航客户端不取消 goal | 当前命令及 20 ms 重传继续，同内容保留编号 |
| 新决策产生不同意图 | 遵守每槽在途约束与 10 秒节拍 | 新点替换目标；洞中/人工交接时机由 B 决定 | 四字段变化生成新编号并替换当前命令 |
| 比赛结束/非比赛阶段 | 未完成请求以 FAILED 收尾，清空槽与队列，停止 `/ref_tx`，继续转发裁判状态；非比赛阶段的新业务请求被拒绝；D 侧客户端同步清理并暂停提交，新一局按下位机新局回读重新开始，`request_id` 继续递增 | 比赛结束的决策 Action 按 Action 约定取消；B 走 Standby 取消自己的活动导航 | 比赛未进行时 D 发送不开火 `(0, 0, false, false)`（[decision-logic.md](decision-logic.md) 第 2.6 节） |

以上是进程内重建边界，不能推定进程重启有持久恢复。D 的决策 tick 抛异常时的处理未在 BBT 设计中定义（[decision-logic.md](decision-logic.md) 第 13 节不加自动保护），不自行增加停车、禁火或清理副作用。

## 6. 修改决策时的入口边界

| 想改的内容 | 边界 |
| --- | --- |
| 决策业务（回家锁存、前哨、巡逻、防抖、购买/复活触发） | 只改决策逻辑，输出意图；执行器进度留在 A/B/C |
| A 采购/姿态触发与结果消费 | 用既有裁判意图客户端；区分"交易成功"与"已发请求"，结果只处理一次，新请求用新编号 |
| B 目标提交与取消 | 用点 ID/途经点 ID，显式取消自己的 goal，不接管洞内/起伏流程 |
| C 目标与开火意图 | 用四字段意图接口；命令送达与战斗结果分开，重传归 C |

先确定任务输入、输出、保持/结束/抢占和结果消费，再改决策逻辑；桥与 A/B 的实现、接口、执行树和运行配置的修改须先获用户明确授权（根目录 AGENTS.md）。
