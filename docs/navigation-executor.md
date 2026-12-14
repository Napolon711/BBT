# B 导航执行器设计（BBT 适配版）

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

整理日期：2026-11-29。本文由 27BT-UC 的 B 导航执行器设计与选洞方案按 BBT 设计要求改编，从属于 [decision-logic.md](decision-logic.md)：B 的职责、Action 语义、人工接管和执行顺序沿用 27BT-UC 基线，该文第 12 节列出的地图/点表/标定/起伏差异以该文为准，本文展开执行细节。该文第 15 节的未定义项在本文同样保持未定义，不补自动保护行为。本文是设计要求，不表示 BBT 已按此实现。

## 1. 定位与职责边界

B 是独立常驻节点，拥有自己的执行树并自行 tick；D 的主树重建不重建 B，也不清除 B 正持有的人工任务或通行进度。

B 负责：查所选点表、区域分类、跨区路由与选洞、操作手坐标处理与人工接管、下发导航目标、发折叠与展开指令、驱动完整过洞与起伏通行、按结果回传 D。

B 不负责：战术决策、开火、采购、自瞄、速度控制。**B 不发布任何速度指令，`/cmd_vel` 与 `Twist` 不属于 B；`/goal_pose`、`/nav_status`、`/nav_cancel` 也不参与 B，导航只用标准 Nav2 Action。** B 不判断车是否停稳——Nav2 返回成功即代表已到点且已停住。

## 2. 三类点

| 名称 | 来源 | B 的用法 |
| --- | --- | --- |
| 决策目标点 ID | D 的 Action Goal | 查所选点表得坐标，作为一次 `NavigateToPose` 的最终目标 |
| 决策有序途经点 ID | D 的 Action Goal | 本质仍是普通导航目标点，按顺序逐个 `NavigateToPose`；当前 BBT 决策只发空数组 |
| 洞中心 | 所选点表洞记录 | 全流程中唯一真正的 Nav2 途经点，只作为 `NavigateThroughPoses` 的中间位，不单独停车 |

例：D 给 `target_point_id=203, route_point_ids=[28,40]`，B 依次导航到 28、40、203；每一段之间自行判区，必要时插入过洞或起伏通行。

## 3. 接口

Action 与全部话题端点见 [decision-logic.md](decision-logic.md) 第 5 节，本文不重复定义。执行侧约定：

- B 的业务终态只有成功和取消，没有 FAILED。到达 D 的最终目标成功；D 换目标、主动撤销或比赛结束取消。非法最终点或途经点 ID 在接受阶段直接拒绝，不进入执行。Result 为空，因为只有成功和取消，不需要状态字段；结果里不放 status、失败原因、到达点 ID 或业务 `request_id`。
- **没有 -1 之类表示停车的哨兵值，也没有停车指令**，D 不发停车。
- phase（0 空闲 / 1 普通导航 / 2 过洞含模式/折叠/展开等待 / 3 操作手占用）随 Action feedback 与 `/navigation_executor/phase` 持续发布，无活动决策 Goal 时仍发布；D 在 phase 2 抑制开火意图。起伏通行按普通导航动作执行并报告 phase 1。
- 替换未完成的普通导航时，只取消 B 自己持有的那个 Nav2 goal handle，不用全局 cancel 话题：跨话题发送顺序不保证，全局 cancel 可能把刚下发的新目标一起清掉。旧回调按 goal 代数隔离。
- B 订阅 `/odom`（Nav2 `map` 系）与 A 的 `/referee/state`（不再直接订阅 `/referee/summary`）；操作手目标、`referee_alive`、`game_progress`、`out_of_combat` 均来自 A。底盘模式与折叠话题见 [communication-design.md](communication-design.md)。

## 4. 区域判定

- 区域分类读取所选地图 profile 的 `regions`：位置落在哪个 region 的多边形里就属于哪个 region，不设 priority；每个 region 可有多个多边形（[decision-logic.md](decision-logic.md) 第 4 节）。
- 本车转换位姿与操作手坐标**共用同一个判区函数**；洞中心不判 region。
- 点表中普通点与通道侧点的 `region` 由人工填写，多边形分类不自动改写点表标签。
- 27BT-UC 基线要求分区配置全覆盖：任意场内点都能得到唯一 region，不存在"未知"region。BBT 的 region 数据由用户提供，同样按全覆盖要求填写；UC 的镜像多边形机制不搬用——BBT 的 D 侧数据已是己方视角，B 不做红蓝变换。
- 洞中冻结：穿越期间区域保持为出发侧 region（上洞时记录），导航到出口对正点成功后一次性更新为出口侧。理由是洞内几何判区会翻面，"区域变了"会误触发重规划。起伏通行同样在到达出侧对正点后更新 region。

## 5. 跨区路由

通行关系由当前选中的完整点表提供（[decision-logic.md](decision-logic.md) 第 6 节）：同 region 直接导航；该表 `direct_region_pairs` 中的 region 对直接导航；洞边由该表洞记录给出，`enable_tunnel=true` 才建立；起伏边由该表起伏记录给出，地图 `enable_rough_terrain=true` 才参与。B 从这些数据构造 region 图，不写死区域名或拓扑；更换 profile/点表后不沿用旧表连接关系。

仅有洞边参与的路线沿用 27BT-UC 选洞规则：

1. 从目标区域反向 BFS，求每个区域到达目标所需的最少洞数 `h(region)`。
2. 只保留一端连接当前区域、另一端满足 `h(next) = h(current) - 1` 的洞，保证每步向目标推进，不绕圈、不多穿无必要的洞。
3. 对该候选集计算当前位置到各洞中心的欧氏距离，选最近者。比较的是**当前位置到配置洞中心**，不是入口距离、终点距离或全程距离之和。
4. 等距按洞唯一名称的稳定顺序（如字典序）决定，不随机，结果不受点表 YAML 顺序影响。
5. 定位无效、坐标非有限、目标不可达或候选为空时，不静默回退"洞表第一条"，不产生 FAILED 终态。
6. 多洞路线在每次完整出洞后按当时最新位置重选下一洞；同段 tick 或位置轻微变化不重选；入口导航确认后沿用既有锁定，新任务按第 7 节语义暂存。

起点 region 取第 4 节的当前 region；终点 region 取目标点或操作手点所属 region。洞的入口对正点必须取**绑定到当前出发区域的那个**，不能按距离就近选；反向通行时交换入口和出口，洞中心不变。

包含多条起伏边、或洞与起伏边可组合出多条路线时的路线代价/优先规则属 [decision-logic.md](decision-logic.md) 第 15.2 条待定项。对不在通行关系中的跨 region 请求，B 不提交 Nav2 目标、不报告成功，Action 保持 RUNNING 直到 D 取消或替换。

## 6. 过洞流程

开局底盘 ROTOR 由电控设置。每个洞按以下顺序执行：

1. 保持 ROTOR，`NavigateToPose` 到绑定到出发区域的对正点，等导航成功。
2. 持续发 `/chassis_mode_cmd=3`，直到最近一次 `/chassis_mode=3`（FOLLOW）。
3. 持续发 `/fold_cmd=1`，直到 `/fold_state=2`（已折叠）。
4. 一次提交 `NavigateThroughPoses [洞中心, 出侧对正点]`，等导航成功；洞中心是连续通过的中间位，不停车、不单独产生完成结果。
5. 持续发 `/fold_cmd=2`，直到 `/fold_state=4`（已展开）。
6. 持续发 `/chassis_mode_cmd=2`，直到 `/chassis_mode=2`（ROTOR）。
7. 完成本洞并更新到出口侧 region；以 ROTOR 去下一洞入口，逐洞重复，最后去原始目标。

没有"等待停稳"、"发零速度"、"在洞中心停车"步骤。这些等待节点都是 StatefulActionNode，只返回 RUNNING 或 SUCCESS：先检查目标状态，未达到则每 tick 重发对应命令，达到后停止发送并进入下一节点；没有超时失败、重试上限或失败终态。反馈采用最近一次缓存值，连续状态帧和单次完成反馈均可驱动。过洞全程使用有记忆的 Sequence，使展开和恢复 ROTOR 期间不重新执行已完成的折叠与 FOLLOW 节点。折叠中仍发折叠，展开中仍发展开。

穿越一旦开始，当前洞执行到出侧对正点、展开和 ROTOR 确认后才切换到新任务；新决策目标或人工坐标不会使已提交穿越掉头。

## 7. 起伏通行

`enable_rough_terrain=true` 且路由选中一条起伏边时触发（[decision-logic.md](decision-logic.md) 第 7.3 节）。B 按起点 region 从该通道两个对正点中选入口和出口：

1. `NavigateToPose` 到入侧起伏对正点。
2. 入口段成功后，持续请求 FOLLOW，直到 `/chassis_mode` 回报 FOLLOW。
3. `NavigateToPose` 到出侧起伏对正点。
4. 出侧段成功后，持续请求 ROTOR，直到 `/chassis_mode` 回报 ROTOR。
5. 更新到出侧 region，继续到原始目标。

不折叠、不展开，不调用洞用 `NavigateThroughPoses`；两侧点按各自人工 region 绑定，点表顺序不定义通行方向，反向通行时交换入口和出口。已提交的起伏通行按与过洞相同的"完成当前通行后处理新任务"方式暂存新目标。

## 8. 操作手接管与交还

### 8.1 有效性判定

B 从 A 的 `/referee/state` 读取，三条同时成立才建立/替换人工任务：

1. `referee_alive == 1`；
2. `has_operator_target == true`（A 已在原始官方坐标中完成 `(0,0)` 无目标判定，B 不从变换后坐标重新推导有效性）；
3. 坐标与上一次记录的不同（去重；同坐标是裁判重发）。

`has_operator_target=false` 不建立新任务，也不清除现有任务；`referee_alive=0` 阻止建立新任务，但不单独中断现有任务。

### 8.2 任务生命周期

- "上一次操作手坐标"与"当前人工任务"分开保存。释放人工任务只清任务，不清坐标记录，否则重发的同一点会被误判为新点击。
- 人工任务优先于 D 的自主目标；人工任务期间只保留最新决策 Goal，其 Action Goal 保持未完成（RUNNING）。D 的 Goal 恰好等于当前人工点时也不释放、不提前成功。
- **没有超时**。人工任务只在两种情况下结束：操作手给出不同坐标替换，或到达最终人工目标后连续脱战满 10 秒。
- 到点后看裁判 `out_of_combat`：连续为 1 累计满 10 秒才释放；中途变为 0 则清零重计。计时只更新时间戳，不因裁判数据更新而重发导航目标。出现新操作手坐标时，到达计时与脱战计时一并清零。
- 释放后不判断"目标是否已满足"，直接把最新决策目标交给导航；已经在点上时导航会立刻成功。
- 到达人工点**不向 D 报告任何决策成功**。
- 比赛不进行时，B 清除人工任务和坐标去重记录。

### 8.3 与决策目标冲突

| 场景 | B 的行为 |
| --- | --- |
| 人工任务生效中，D 提交新目标 | 记为待执行的最新决策目标，不执行；D 的 Action Goal 保持未完成 |
| 洞外收到新的操作手坐标 | 替换当前目标，取消 B 自己的旧导航 goal，改去新点；新点同样判区、按通行关系路由 |
| 已提交洞穿越期间收到新人工坐标或 D 换目标 | 只记最新一条；当前洞照常走到出侧对正点、展开和 ROTOR 确认后再执行 |
| 已提交起伏通行期间收到新目标 | 同上：先到出侧起伏对正点并恢复 ROTOR，再处理最新目标 |
| 连续脱战满 10 秒 | 释放人工任务，取当时最新的决策目标按正常流程执行 |

人工目标不吸附到点表 ID，与自主目标共用同一套通行开关和路由表。

## 9. 返回语义

D 的一次导航 Action 只有成功和取消两种结束方式：

- 到达 D 给的最终点 → Action SUCCEEDED。
- D 换目标、主动撤销或比赛结束 → Action CANCELED，由发起取消的一方处理。
- 结果回来之前 → 一直 RUNNING，包括人工占用、尚未开始、普通导航、模式/机构反馈等待、过洞和起伏通行。
- 非法点 ID 在接受阶段 REJECT，不产生已接受 Goal 的 FAILED 终态。

B 没有 FAILED 终态，D 的等待逻辑没有失败分支。操作手到点不代表决策到点。折叠或展开始终不确认时，B 保持在当前阶段，phase 持续为 2，持续发送当前目标命令直到反馈确认；这属于卡住等待人工处理，不自动来回切换机构。

## 10. 执行树与运行状态

树结构以 [decision-logic.md](decision-logic.md) 第 10 节为准：比赛门控用 ReactiveSequence、人工优先级用 ReactiveFallback、单次跨洞/起伏用有记忆 Sequence、释放分支用 ForceFailure；跨 tick 的导航、通行与反馈等待用 StatefulActionNode。

| 节点类别 | 节点 | 用途 |
| --- | --- | --- |
| `SyncActionNode` | `ReadInputs`、`ObserveOperator`、`PrepareTunnel/Rough`、`CompleteTunnel/Rough`、`ConsumeOperator`、`Select*Target` | 单 tick 内更新输入/运行事实或选定本段任务 |
| `StatefulActionNode` | `NavigateToPose`、`NavigateThroughPoses`、`SetFollow`、`SetRotor`、`RequestFold`、`RequestUnfold` | 跨 tick 等待 Nav2 Action 结果或电控反馈 |
| `Condition` | `MatchRunning`、`HasOperatorTask`、`OperatorClear10s`、`NeedsTunnel/Rough`、`Folded`、`Unfolded` | 判定并选择树分支 |
| 控制节点 | `ReactiveSequence`、`ReactiveFallback`、有记忆 `Sequence`、`ForceFailure` | 表达比赛门控、人工优先级及单次通行顺序 |

`TunnelTransaction` 沿 `PrepareTunnel → NavigateEntry → SetFollow → RequestFold → TraverseTunnel → RequestUnfold → SetRotor → CompleteTunnel` 组织；`RoughTransaction` 使用 `PrepareRough → NavigateRoughEntry → SetFollow → NavigateRoughExit → SetRotor → CompleteRough`。`ObserveOperator` 只更新人工目标到达状态和连续脱战计时，不重新发送导航目标；`ForceFailure` 包住释放分支，释放完成后本 tick 的 fallback 继续落到最新决策目标。

运行事实由 B 持有，不放在树节点对象成员中，树被 halt 也不丢进度：当前区域（含通行期间冻结标记）、当前人工任务及到达/脱战计时、与任务分开保存的上次操作手坐标、最新待执行决策 Goal、决策途经点游标、当前 Nav2 goal handle、当前洞事务及进度、当前起伏通行事务及进度。状态表达物理/任务事实，不以独立业务阶段状态机控制执行。

## 11. 比赛待机与边界

比赛进行时 B 推进自己的目标及通行树；比赛不进行时走 Standby，取消 B 自己的活动导航。比赛结束的决策 Action 按 Action 约定取消。B 不发零速度、不发送速度指令，也不主动展开折叠机构。

## 12. 明确不做

- 不设 FAILED 业务终态；不做失败重试、冷却、备用路线、自动停车或速度覆盖。
- 不做导航失败超时；Nav2 返回 ABORTED/外部取消等非成功结果的处理未定义（[decision-logic.md](decision-logic.md) 第 15.5 条），不自定恢复行为。
- 不支持的 region pair 不提交 Nav2 目标，Action 保持 RUNNING；该等待状态的 phase 显示值未定义（第 15.6 条）。
- 折叠或展开始终未确认时，只保持当前机构状态持续发送命令，不自动来回切换，不设折叠超时。
- 不判断车位是否停稳，不补发速度。
- 不修改导航栈、A、C。
- 不恢复操作手 60 秒或其他超时机制。
- 不新增任何"停车"语义的字段或指令。
