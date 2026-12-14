# BBT 完整设计方案

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

整理日期：2026-11-29。

本文是 BBT 设计总纲，其余设计文档均从属于本文。决策业务采用本文第 2 节；B 的职责、Action 语义、人工接管和执行顺序沿用指定的 27BT-UC B 执行器设计（BBT 适配版见 [navigation-executor.md](navigation-executor.md)），本文明确列出的地图/点表/起伏需求是新增差异。操作手输入仍由 A 按 `own_team` 转成己方 `decision` 坐标，B 不增加操作手坐标声明或第二次红蓝变换。B 的地图变换按所选地图配置开关启用。

相对于 UC 的 B 设计，本文加入用户明确提出的 BBT 要求：地图及点表可替换、地图标定开关、无前哨地图开关、显式过洞开关、每张点表自有的洞或起伏数据（两者只能有一种），以及由地图输入决定的区域通行关系。UC B 设计中的其余职责、接口语义、导航流程、人工接管、行为树表达和等待规则照搬。没有在这些基线中定义的内容标为待定，不自行增加保护逻辑。

从 27BT-UC 改编的配套设计文档从属于本文，只展开本文引用的基线细节，与本文冲突时以本文为准：[communication-design.md](communication-design.md)（电控线协议与 A 裁判执行器）、[coordinate-pipeline.md](coordinate-pipeline.md)（坐标管线）、[navigation-executor.md](navigation-executor.md)（B 导航执行器）、[decision-executor-contract.md](decision-executor-contract.md)（D 调用 A/B/C 的边界）。

## 1. 系统职责

BBT 使用纯规则决策，不运行 RL。系统由决策 D、裁判执行器 A、导航执行器 B、自瞄执行器 C，以及提供 ROS 数据和命令通道的外部桥接、定位、Nav2、电控和自瞄组成。

| 部分 | 职责 |
| --- | --- |
| D 决策 | 依据比赛、血弹资源和前哨状态，选择自主目标点 ID；提交导航、裁判和自瞄意图 |
| A 裁判执行器 | 接收裁判状态和 D 的裁判意图，转发状态、执行采购/姿态请求并返回关联结果 |
| B 导航执行器 | 独立持有导航行为树；查询点表、判区、路由、执行人工坐标任务、过洞或起伏通行，并将目标结果和阶段反馈给 D |
| C 自瞄执行器 | 将 D 的自瞄意图送给外部自瞄并处理接收回执；目标识别、跟踪和实际射击由外部自瞄系统完成 |
| 外部桥接及设备 | 提供 B 所需 ROS 定位、裁判、底盘模式、折叠状态与命令，以及 Nav2 Action 服务 |

D 运行决策树并经 ROS 接口调用 A、B、C。B 是独立常驻节点并持有自己的执行树；C 是独立自瞄执行节点；A 的请求状态归 A 执行器持有。D 的树重建不重建 B/C/A 执行器，也不清除 B 正持有的人工任务或通行进度。

B 不做战术选择、采购、敌我识别、瞄准或速度控制。B 不发布速度指令；Nav2 导航成功表示该段目标已到达并停住。B 的通行事务只驱动 Nav2、底盘模式和折叠机构。

## 2. 决策逻辑

默认决策频率为 20 Hz。比赛进行时更新回家锁存，独立检查自主买弹和回血，再按回家、己方前哨夺回、对方前哨争夺、巡逻的顺序产生移动候选。比赛状态采用 `game_progress=4`。业务优先级由行为树的条件、动作和控制节点表达。

### 2.0 总览

保底决策每秒 20 拍，比赛进行时每拍按顺序做三件事。先定这个总结构，细节在后面各节（2026-11-30 用户确认先定总决策）：

**资源**（和去哪无关，细则见 2.2、2.5 节）

- 回家锁存：血量低于 30%，或地图看弹量且弹量低于 50 发，锁存成立；血量回到 60% 以上且弹量回到 150 发以上，解除。
- 远程换弹，只在地图开关打开时做：弹量少于 30、金币够 200、脱战，换 100 发。不远程买血。

**去哪**（从上到下取第一个成立的，细则见 2.1–2.5 节）

1. 回家锁存成立：只缺血就回 home 点；缺弹时，本车在中央高地（UC 的 mid）且有由我方完全控制的前哨增益点，就去那个增益点，否则也回 home 点。
2. 己方前哨要夺回，去 retake 点。
3. 对方前哨要争，去 outpost 点。
4. 巡逻：按点表顺序循环，到点或满 15 秒换下一个；没有巡逻点就待在 home 点。

第 2、3 条和第 1 条里的前哨增益点只在有前哨的地图生效，由地图开关决定（第 4 节）。基地和堡垒增益点现在只放进点表、只留开关，没有规则。

**给自瞄的意图**（2.6 节；用户 2026-11-30 决定这部分暂不细化）

**决策不管的**：路线、过洞、起伏、操作手接管归 B；云台找目标归 C（已暂停）；人工购买由操作手直接发给裁判系统。

比赛没进行时待机：不选目标。

### 2.1 自主移动优先级

| 优先级 | 条件 | 目标 |
| --- | --- | --- |
| 1 | 回家锁存成立 | 配置中的 home 点 |
| 2 | 己方前哨需要夺回（条件见 2.3） | retake 点（UC 过洞表为 30） |
| 3 | 对方前哨需要争夺（条件见 2.3） | outpost 点（UC 过洞表为 114） |
| 4 | 前述候选均未选中 | 巡逻点，按点表书写顺序循环；没有 patrol 点时退选 home 点 |

每张点表都配置恰好一个 home 点，回家锁存成立时直接使用，D 不另判点是否“可用”。retake 任务用 `property` 为 retake 的点，outpost 任务用 `property` 为 outpost 的点，不写死点 ID。UC 过洞表各只有一个，分别是 30 和 114（2026-11-30 用户确认）；UC 不过洞表有它自己的巡逻、retake、outpost 点，都在 own_low，和过洞表不同。同一性质的点多于一个时取书写顺序中的第一个。D 不判断该点从当前区域能否到达，路由由 B 处理。点表没有 retake 点或 outpost 点（例如无前哨的地图）时跳过对应候选。没有 patrol 点时选 home 是巡逻候选的退选，不建立回家补给锁存。点 ID 和点数属于地图配置，不是决策代码常量。

### 2.2 回家补给锁存

| 条件 | 默认规则 |
| --- | --- |
| 触发回家 | 血量比例低于 30%，或已知弹量少于 50 发 |
| 解除回家 | 血量比例至少 60%，且参与监控的弹量至少 150 发 |
| 弹量未知 | 不触发低弹回家，也不阻止血量恢复后的解除 |
| 不监控弹量 | 地图 `resources.monitor_ammo=false` 时仅按血量锁存和解除 |

血量和受监控弹量需同时恢复才解除。购买使资源恢复时照常更新锁存，不要求先到 home 点。

资源规则按地图 profile 的开关生效，同一套规则要同时适用于 UC 和 UL（2026-11-30 用户确认）。决策只读开关，不按地图名写分支：

| 规则 | 开关（map profile） | UC | UL |
| --- | --- | --- | --- |
| 回家锁存看弹量 | `resources.monitor_ammo` | 开：已知弹量少于 50 发触发 | 关：哨兵允许发弹量固定 750 发，比赛中不能增加 |
| 远程换弹 | `resources.remote_ammo` | 开，须脱战 | 关 |
| 前哨任务、前哨增益点补给 | `enable_outpost` | 开 | 关：没有前哨 |

前哨增益点补给不单列开关，并入 `enable_outpost`（2026-11-30 用户确认）。

两项 `resources` 开关每张地图都必须显式写出，便于修改；UC 全开，UL 全关。开关关着的规则不检查、不发请求。神秘地图的两项开关未知（2026-11-30 用户确认），数据待定。

地图 profile 另有两个增益点开关：`enable_base_gain`（基地增益点）和 `enable_fortress_gain`（堡垒增益点），UC 开、UL 关、神秘地图未知（2026-11-30 用户要求加上）。它们对应的决策规则还没定，见第 15 节第 15 项。

不需要开关、只作为规则事实记录的部分：补给区回血 UC 为每秒上限血量的 10%（比赛 4 分钟后脱战时 25%），UL 为 25%，UC 的再乘后勤系数 λ；UC 哨兵激活己方补给区增益点还能领允许发弹量，每分钟攒 100 发、可以累积（RMUC 2027 规则手册 PDF 第 78 页）；增益点换弹 UC 可在补给区和己方完全控制时的己方前哨站增益点进行，UL 哨兵不能换弹。UC 依据 RMUC 2027 规则手册 V1.0.0（PDF 第 74、77、78、95、107 页）。UL 依据 RMUL 2027 规则手册 V1.0.0（回血、经济与补给各节；页码待对照手册原文核对）。

### 2.3 前哨任务

只有前哨血量和控制状态均已知时，才判断该侧状态。控制码 0 表示己方完全控制、1 表示己方临时控制、2 表示己方未控制。

需要处理的条件（2026-11-30 用户确认）：

- 己方前哨需要夺回：血量为 0，或控制码不是 0（临时控制、未控制）。血量为 0 而控制码仍为 0 时同样去；只有“血量大于 0 且控制码为 0”才算安好。这一点不采用 27BT-UC“血量为 0 不单独触发”的做法。
- 对方前哨需要争夺：控制码不是 0（临时控制、未控制），与血量无关；血量为 0 不单独表示任务完成。
- 己方 retake 优先于对方 outpost：两边都需要处理时先去 retake 点，己方前哨恢复安好后对方前哨仍需要争夺就去 outpost 点。
- 未知状态不当作失守，不产生候选。

比赛进行中、`enable_outpost=true` 时，全部情况与去向如下：

| 己方前哨 | 对方前哨 | 去向 |
| --- | --- | --- |
| 安好（血量 > 0 且控制码 0），或未知 | 己方完全控制（控制码 0），或未知 | 巡逻（2.4 节） |
| 安好，或未知 | 控制码 1 或 2，任意血量 | outpost 点（UC 过洞表为 114） |
| 血量 0 且控制码 0 | 任意，含未知 | retake 点（UC 过洞表为 30） |
| 控制码 1 或 2，任意血量 | 任意，含未知 | retake 点（UC 过洞表为 30） |

回家锁存成立时，上表各行都先去 home 点，锁存解除后回到对应的一行。到达 retake 点或 outpost 点后停留，直到该候选不再成立或更高优先级候选被选中；换目标按 2.4 节防抖。

`enable_outpost=false` 时（当前为 UL 和神秘地图）不判断上表，回家锁存不成立时直接巡逻。关闭前哨任务开关不关闭独立的回家补给规则；因此“无前哨地图只巡逻”指无回家资源任务时只按 2.4 节的巡逻规则移动。

BBT 不设固定开局（2026-11-30 用户确认）：比赛开始即按 2.1 节选目标，不采用 27BT-UC 的固定开局流程。

前哨任务期间给 C 的意图见 2.6 节：路上自由开火，到达 retake 点或 outpost 点后优先打击前哨。

retake 点上同样优先打前哨的依据是规则（RMUC 2027 规则手册 V1.0.0，PDF 第 95、97 页）：己方前哨阵地被对方完全控制后，阵地上的前哨站已重建为对方所有（500 血），击毁它是把对方打回临时控制的方式。

### 2.4 巡逻和目标防抖

巡逻点就是 `property` 为 patrol 的点；它们的巡逻顺序就是这些点在点表中的书写顺序（UC 过洞表为 28、40、70、101，UC 不过洞表为 301、302、303、304、305、306），不另配巡逻名单。六张表彼此独立；没有 patrol 点表示该组合没有巡逻目标，随后沿用无巡逻点时的回 home 规则。

巡逻按上述书写顺序循环。首次进入巡逻或当前点不在巡逻点之中时，取离本车最近的巡逻点；无位置时取顺序中的第一个。当前巡逻点已到达，或目标生效时间达到 15 秒时，选择下一个点；到达状态锁存，不因短暂离开清除。

普通自主目标首次建立时立即生效。后续目标需连续 3 帧一致，且当前目标已生效至少 2 秒或已到达，才替换当前目标。回家目标使用同一防抖；相同目标不重置生效时间。这里的帧数和时长是决策换点规则。

### 2.5 补血补弹

补血补弹方案（2026-11-30 用户确认）。什么时候算缺、什么时候补完见 2.2 节的回家锁存：血量低于 30% 算缺血，弹量低于 50 发算缺弹（地图看弹量时），血量回到 60% 以上且弹量回到 150 发以上才算补完。购买检查独立于移动目标选择，移动过程中仍可检查并提交购买请求；人工购买直接作用于裁判系统，不由 BBT 重复发单。

复活由电控发送，和决策无关；决策不处理复活，也不需要知道电控用哪种复活方式（2026-11-30 用户确认）。

去哪（按顺序取第一条成立的；2026-11-30 用户确认）：

1. 只缺血：回 home 点。home 点就是补给区增益点，回家同时能回血和领弹。
2. 缺弹，本车在中央高地（UC 的 mid），并且有由我方完全控制的前哨阵地（控制码 0，不论阵地在哪一侧）：去它的前哨增益点。
3. 其余情况：回 home 点。

“在中央高地”按本车所在区域判断：本车和那个可用的前哨增益点在同一区域（UC 下都在 mid），不另画多边形。无前哨的地图没有第 2 条。

这样选的依据：home 两样都给，弹免费（每分钟攒 100 发），回血也最快；前哨增益点回血只有一半，换弹要花钱，好处只是离中央高地近。所以只缺血时不去，缺弹又正好在中央高地才去。

“我方完全控制”看的是阵地控制权，不是位置：规则里一方完全控制一处前哨阵地后，就能激活该阵地对应的前哨站增益点（RMUC 2027 规则手册 V1.0.0，PDF 第 95、107 页）。所以己方一侧的增益点（UC 过洞表 201）在己方前哨阵地控制码为 0 时可用；对方一侧的增益点（203）在对方前哨阵地控制码为 0、也就是被己方完全控制时可用。

缺弹时和前哨占领的关系：

| 己方前哨阵地 | 对方前哨阵地 | 能去的前哨增益点 |
| --- | --- | --- |
| 我方完全控制 | 任意 | 201 |
| 不是我方完全控制 | 我方完全控制 | 203 |
| 不是我方完全控制 | 不是我方完全控制 | 没有，回 home 点 |

两个都能去时取点表顺序靠前的 201（2026-11-30 用户确认）。

到了以后：

- home 点：站上就自动回血、自动领攒下的弹。领完还不到 150 发，就做增益点换弹补足到 150 发。
- 前哨增益点：做增益点换弹补足到 150 发，同时自动回血；缺血的话等回到 60% 再走。
- 增益点换弹用 A 的 `LOCAL_AMMO`，10 金币 10 发，不要求脱战，一次请求补足到 150 发（向上取整到 10 的倍数）。

规则里的回血途径（RMUC 2027 规则手册 V1.0.0，PDF 第 74、77、95、107 页）。下表的速率和比例都再乘后勤系数 λ = 1 − 己方基地已损失血量 / 20000，最低 0.5：

| 途径 | 条件 | 效果 |
| --- | --- | --- |
| 己方补给区增益点 | 位于补给区即算激活 | 每秒回上限血量的 10%；比赛 4 分钟后且脱战时 25%，不脱战立即退回 10% |
| 由我方完全控制的阵地的前哨站增益点 | 站上激活 | 补给区当时回血速率的一半 |
| 远程兑换血量 | 脱战；价格 50 + 已进行分钟数 × 20 金币 | 6 秒后回上限血量的 60%；6 秒内战亡则无效、不退款 |

复活不在本表里：复活由电控处理，和决策无关。

脱战指连续 6 秒没发射弹丸且没被扣血。决策不发远程回血请求：买血太贵（2026-11-30 用户决定）。

路上才远程买（只在地图 `resources.remote_ammo` 打开时，本车不在补给点上才买；2026-11-30 用户确认）：已知弹量少于 30 发、裁判判定脱战、金币至少 200，远程换 100 发（150 金币，成功后 6 秒生效），默认尝试间隔 10 秒。到了补给点就不再远程买，只用增益点换弹，因为更便宜。远程买完如果不再缺血缺弹，就不用再去补给点，直接归队，这由锁存的解除规则自然得到。

基地增益点和己方堡垒增益点不列进去处，只留开关：基地增益点换弹要花钱又不回血，比不上 home；己方堡垒只在己方前哨阵地不被己方控制时生效，给储备弹量和防御，但储备弹量是站在堡垒上期间用的，它是据点不是补给站。

规则依据（RMUC 2027 规则手册 V1.0.0）：哨兵激活己方补给区增益点可领允许发弹量，每分钟攒 100 发、可累积（PDF 第 78 页）；增益点换弹不要求脱战，17 mm 为 10 金币 10 发，哨兵可在激活增益点时经裁判串口自行兑换（第 77、78 页）；前哨站增益点只有己方完全控制前哨阵地时才能用，回血速率是补给区的一半（第 95、107、74 页）；飞镖命中前哨站后其增益点失效 30 秒（第 112 页）；远程兑换 150 金币 100 发，要求脱战，成功后 6 秒生效（第 77、78 页）；己方堡垒增益点在己方前哨阵地不被己方控制时生效（第 108 页）。

### 2.6 给自瞄的意图

D 给 C 的意图是 `(target_type, target_id, fire, free_fire)`。`target_type`：0 无指定，1 机器人，2 前哨建筑，3 基地。前哨的 `target_id` 按位置取，不按归属：0 是己方阵地上的前哨站，1 是对方阵地上的前哨站（2026-11-30 用户确认）。保底决策只用下表几种：

| 情况 | 给 C 的意图 |
| --- | --- |
| 巡逻、回家（路上和到点） | 自由开火：`(0, 0, true, true)` |
| 去 retake 点、outpost 点的路上 | 自由开火：`(0, 0, true, true)` |
| B 报告 retake 点到达之后 | 优先打击己方阵地上的前哨站：`(2, 0, true, false)` |
| B 报告 outpost 点到达之后 | 优先打击对方阵地上的前哨站：`(2, 1, true, false)` |
| 优先打前哨期间，从到点起受到的伤害比到点时多 120 | 改为自由开火，让自瞄自己打来犯的敌人（2026-11-30 用户确认） |
| 过洞期间（phase 2） | 抑制开火（第 9 节） |
| 比赛没进行 | 不开火：`(0, 0, false, false)`。比赛中裁判链路失效（`referee_alive=false` 且 `game_progress=4`）时改为 `(0, 0, true, true)`，把目标选择和开火交给自瞄；未收到裁判数据时不开火。待机规则沿用 27BT-UC（2026-11-30 用户确认） |

“到达”以 B 的 Action 结果为准（最终点到达为 SUCCEEDED）。优先打击前哨的意图保持到目标更换或该任务结束，之后按当前目标重新给出意图。决策不看那座前哨站的血量，到了点照发；前哨站不在时自瞄打什么由自瞄决定。

“一次受到击打”的算法（2026-11-30 用户确认）：到达 retake 点或 outpost 点那一刻，记下裁判的 `injury_total_damage`（哨兵本次存活期间受到的累计总伤害）；之后这个数比记下的值多 120，就改成自由开火；离开这个点或换目标就清零，下次到点重新记。只算在这个点上挨的打，回血不影响；超过后不切回，直到离开。

掉血后找不到目标时让云台找目标（2026-11-30 用户要求。同日用户决定暂停：等看过自瞄源码后再讨论，在此之前 C 和桥都不改，这里只保留需求）：

- 新增一个话题，由自瞄回报当前是否有打击目标；只报有无，不含目标身份。
- 触发条件：本车血量比满血量掉了超过「待定比例」，且未处于脱战状态（裁判 `out_of_combat=0`），且自瞄回报没有打击目标。
- 动作：由 C 经桥给电控发一个角度，电控让云台转这个角度。电控不回反馈，只看自瞄的回报。
- 条件仍满足而自瞄仍没有目标时再发，直到自瞄回报有打击目标。
- 比例、每次转多少度、隔多久再发、话题名和消息、电控线协议都待确认，见第 15 节第 12 项。

## 3. D 与执行器的交接

D 只提交业务意图，不执行导航、过洞、起伏、底盘模式、折叠或展开。

| 执行器 | D 提交内容 | BBT/UC 基线中的结果含义 |
| --- | --- | --- |
| A | 一次裁判采购或姿态请求 | 裁判回读是否达到请求目标 |
| B | 最终点 ID 与有序途经点 ID | 最终决策目标已到达；取消由 Action 表示 |
| C | 目标类型、目标 ID、开火与自由选敌意图 | 自瞄收到当前意图，不代表命中或任务完成 |

决策输出点 ID，不输出 map 坐标。B 查点表并处理区域路由。D 的导航 Action 不使用负 ID 表示停车，也不发送停车命令。

### 3.1 A 转发的地图与位置数据

A 接收桥提供的 `/referee/summary`，向 D 和 B 发布 `/referee/state`。BBT 沿用 27BT-UC 的 A 坐标职责：A 按 `own_team` 处理操作手官方场地坐标，并在发布前产生操作手目标存在标志及己方 `decision` 坐标；B 直接消费该结果，不再做红蓝转换。`RefereeState` 保留宽裁判状态，另含 B 所需的 `has_operator_target`、`operator_target_x`、`operator_target_y`。

| A 转发字段 | 表示 | 消费职责 |
| --- | --- | --- |
| `heavy_x/y`、`standard_3_x/y`、`standard_4_x/y` | 己方重装、3 号和 4 号步兵位置 | 宽裁判状态可以带这些坐标；保底 D 不读取或依赖它们 |
| `enemy_x/y[4]` | 敌方 1、3、4、7 号机器人位置 | 宽裁判状态可以带这些坐标；保底 D 不读取或依赖它们 |
| `has_operator_target`、`operator_target_x/y` | 操作手目标是否存在及己方 decision 坐标 | B 用于人工导航；D 不把坐标当作自主点 ID |
| 比赛阶段、己方资源、前哨状态、购买资格、脱战状态 | 决策所需裁判业务状态 | D 使用对应业务字段；B 只读比赛和人工任务生命周期所需字段 |

操作手坐标存在性由 A 在红蓝变换前按既有 `(0,0)` 协议判定；变换后的坐标即使为 `(0,0)` 也可有效。`own_team` 仅提供给 A，不选择地图或点表（D 与 B 均不接收 `own_team`）。D 还订阅 B 发布的 `/sentry_pose`，它是本车位姿，不是 A 转发的队友位置，可用于巡逻候选的近点选择。除操作手目标外，保底 D 不需要 A 转发的队友或敌方坐标。

### 3.2 A 的裁判请求与桥接

A 通过 `/referee/intent` 接收 D 的单项请求。`operation` 为 REMOTE_AMMO、LOCAL_AMMO、REMOTE_HP 或 POSTURE；买弹数量只用于 LOCAL_AMMO，姿态类型/强化标志只用于 POSTURE。`request_id` 由 D 生成并用于关联 `/referee/result`；结果区分 SUCCEEDED/FAILED，并携带请求目标与裁判回读。A 按 operation 对应的请求槽/队列处理，不由 B 或 D 直接写桥接命令。SUCCEEDED 表示裁判回读达到请求的累计目标，不是命令已受理或 HP/弹量已到账；请求参数不可表达或发送后 1.1 秒未达到目标时返回 FAILED，不自动重试。窗口外迟到的裁判兑换仍可能发生，但已发布的 FAILED 结果不改为成功。

A 将裁判业务状态发布到 `/referee/state`。比赛阶段为 4 且已收到首份裁判状态后，A 按 30 Hz 发布 `/ref_tx`，包括没有活动请求时的当前累计目标；比赛外以 FAILED 收尾未完成请求、清空请求队列并停止 `/ref_tx`，但继续转发裁判状态。非比赛阶段的新业务请求被拒绝；新一局使用裁判的新局回读基准，request ID 继续递增。桥只把 `SentryCommand` 字段映射到电控/裁判通信字段，不计算费用、不增加购买次数，也不把串口发送成功视为裁判请求成功。A 的请求结果由裁判回读推进，不由 `/ref_tx` 的发布确认。

### 3.3 C 的自瞄意图转发

D 的长期 AimClient 对 `(target_type, target_id, fire, free_fire)` 去重；内容变化时由 D 的客户端分配新的 `request_id`，并发布完整 `AimCommand` 到 `/aim_executor/intent`。C 不分配或改写 ID，只缓存并通过 `/aim_executor/command` 转发当前消息。C 以 20 ms 周期重发相同命令和 ID；收到外部自瞄对同一 ID 的 `/aim_executor/receipt` 后停止重发，并向 D 发布一次相同 ID 的 `/aim_executor/result`。没有匹配回执时持续重发；回执只表示收到命令，不表示命中、完成瞄准或射击。目标检测、选择执行和射击由外部自瞄负责。

D 给 C 的意图规则见 2.6 节：巡逻、回家和去前哨点的路上自由开火，到达 retake 点或 outpost 点后优先打击前哨，比赛没进行时不开火。前哨以外的 `target_type/target_id` 用法未定义（第 15 节第 8 项），不能从保底导航或敌方位置字段推断。

C 有一项暂缓的新职责（2026-11-30 用户要求，同日决定暂停，等看过自瞄源码后再定）：订阅自瞄回报“当前是否有打击目标”的话题；本车掉血超过待定比例、未处于脱战状态而自瞄没有目标时，经桥给电控发角度让云台转过去找，直到自瞄回报有目标（2.6 节）。为此 C 需要读取 `/referee/state` 中的己方当前血量、上限血量和 `out_of_combat`。细节和电控线协议待定，见第 15 节第 12 项。

## 4. 可替换地图配置

所有结构化地图资料集中在同一份 `maps.yaml`：其中保存 UC/UL 官方图、两张实地 map 图和神秘地图图像的相对路径，以及用户定义区域、六张地图/构型点表和地图级标定样本。五张图片文件与 `maps.yaml` 一起放在同一地图资料包中。标定样本不从点表生成。地图数据文件不保存当前选择；运行时向 D 和 B 显式传入 `map_type` 和 `enable_tunnel`，由两项参数选择同一张表。当前只定义选择关系和输入结构，不填入尚未提供的实际地图、点或洞数据：

```yaml
maps:
  UC:
    images:
      official: <UC official map image>
      field_map: <UC field-built map image>
      mystery: null
    calibration:
      enable_red_blue_calibration: true
      enable_official_to_map_calibration: true
      transform: {scale: 1.0, rotation_deg: 0.0, translation: [0.0, 0.0]}   # 解出的 Nav2 map→官方图(decision) 相似变换（与 27BT-UC 同方向）；没做实地标定时就是不变换
      tunnel_center_samples: []   # 可选，只是离线标定工具的输入；格式见下
      # tunnel_center_samples 的一条记录：
      #   - tunnel: <洞名>                      # 过洞表里的洞名
      #     official_center_xy: [x, y]          # 官方图里的洞中心
      #     field_map_center_xy: [x, y]         # 实地 map 里的同一个洞中心
    resources:                   # 资源开关：决策只读开关，不按地图名分支；两项每张地图都必须显式写出
      monitor_ammo: true         # 回家锁存看不看弹量
      remote_ammo: true          # 远程换弹
    enable_outpost: true         # 有前哨；前哨任务和前哨增益点补给都由它开关
    enable_base_gain: true       # 有基地增益点
    enable_fortress_gain: true   # 有堡垒增益点
    regions: <由用户确定的 UC region 多边形>
    point_tables:
      enable_tunnel_true:
        points: <UC 过洞完整点表>
        tunnels: <每洞含 id、corners、center 和两个带 region 的对正点>
        rough_crossings: []                     # 过洞表没有起伏：洞和起伏只能有一种
        direct_region_pairs: []                 # UC 过洞表没有直接跨区关系，跨区必须走洞
      enable_tunnel_false:
        points: <UC 不过洞完整点表>
        tunnels: []
        rough_crossings: <每条通道的记录格式同洞：名字、四角、中心、两个带 region 的对正点>
        direct_region_pairs: <本表可直接导航的 region 对>
  UL:
    images:
      official: <UL official map image>
      field_map: <UL field-built map image>
      mystery: null
    calibration:
      enable_red_blue_calibration: true
      enable_official_to_map_calibration: true
      transform: {scale: 1.0, rotation_deg: 0.0, translation: [0.0, 0.0]}
      tunnel_center_samples: []   # 可选，格式同 UC
    resources:
      monitor_ammo: false        # UL 哨兵弹量固定 750 发，不能补；以下两项显式写出，可改
      remote_ammo: false
    enable_outpost: false
    enable_base_gain: false      # UL 没有基地增益点和堡垒增益点；显式写出，可改
    enable_fortress_gain: false
    regions: <由用户确定的 UL region 多边形>
    point_tables:
      enable_tunnel_true:
        points: <UL 过洞完整点表>
        tunnels: <每洞含 id、corners、center 和两个带 region 的对正点>
        rough_crossings: []                     # 过洞表没有起伏：洞和起伏只能有一种
        direct_region_pairs: <本表可直接导航的 region 对>
      enable_tunnel_false:
        points: <UL 不过洞完整点表>
        tunnels: []
        rough_crossings: <每条通道的记录格式同洞：名字、四角、中心、两个带 region 的对正点>
        direct_region_pairs: <本表可直接导航的 region 对>
  unofficial_mystery:
    images:
      official: null
      field_map: null
      mystery: <unofficial mystery map image with point IDs/properties marked>
    calibration:
      enable_red_blue_calibration: false
      enable_official_to_map_calibration: false   # 对齐 27BT_UC nav_to_field.enabled 未标定停车门控；未填表时保持 false，启用该图时改 true + 恒等变换
    resources: <两项开关未知，待定>
    enable_outpost: false
    enable_base_gain: <未知，待定>
    enable_fortress_gain: <未知，待定>
    regions: <由用户在神秘地图上确定的 region 多边形>
    point_tables:
      enable_tunnel_true:
        points: <神秘地图过洞完整点表>
        tunnels: <每洞含 id、corners、center 和两个带 region 的对正点>
        rough_crossings: []                     # 过洞表没有起伏：洞和起伏只能有一种
        direct_region_pairs: <本表可直接导航的 region 对>
      enable_tunnel_false:
        points: <神秘地图不过洞完整点表>
        tunnels: []
        rough_crossings: <每条通道的记录格式同洞：名字、四角、中心、两个带 region 的对正点>
        direct_region_pairs: <本表可直接导航的 region 对>
```

`tunnel_center_samples` 是地图级的可选输入，与六张点表独立，只是离线标定工具的输入。一条记录不可拆开：同一个洞名同时关联官方图与实地 field map 上同一个洞中心。标定在离线工具里做：用它解出实地 Nav2 `map` 系到官方图坐标系（`decision` 系）的相似变换（缩放、旋转、平移，与 27BT-UC 同方向），写进地图 profile 的 `transform`；B 直接加载这个变换，运行时不拟合，红蓝两局共用同一份。没做实地标定时 `transform` 就是不变换（仿真用这个）。验收阈值沿用 27BT-UC 标定工具的默认值：点残差 0.05 米，留一残差 0.10 米，超限就不生成变换（2026-12-01 用户确认）。`enable_red_blue_calibration` 与样本无关，控制 A 是否按 UC `28×15` 对场地坐标（含操作手坐标及队友/敌方位置）做红蓝转换。标定不读取点表洞中心坐标，点表选择也不读取标定结果。神秘地图关闭红蓝转换，未填表时保持 `enable_official_to_map_calibration=false`（未标定停车），启用时改为 `true` 并填恒等变换。

### 4.1 需要人工提供的地图与构型输入

运行时显式传入 `map_type` 与 `enable_tunnel`，两者均无默认值。`map_type` 取 `UC`、`UL`、`unofficial_mystery`；`enable_tunnel=true` 选择该地图的过洞表，`false` 选择不过洞表。两项共同选择六张表之一。`own_team: red|blue` 是仅提供给 A 的阵营参数，不选择地图或点表（D 与 B 均不接收 `own_team`）。两个标定开关属于地图 profile，不是额外运行时选择参数；本方案固定 UC/UL 开启两项标定，神秘地图关闭红蓝转换，官方图到 map 标定开关未填表时保持 `false`（未标定停车），启用时改为 `true` 并填恒等变换。每个 profile 的 `resources` 两项、`enable_outpost`、`enable_base_gain`、`enable_fortress_gain` 也属于地图配置。没有单独的起伏开关：洞和起伏由点表自己写，表里写了什么就走什么。

`map_type` 与 `enable_tunnel` 必须以相同值提供给 D 和 B：D 从所选表读取各点的 `property`；B 从同一表读取点坐标、region 标签、洞/起伏记录和直接跨区关系。`own_team` 单独提供给 A，不进入 `maps.yaml`。这两个地图选择值在一场运行中固定。地图只在启动时选择，换地图就重启整套运行，包括 Nav2 的地图；不做运行中切换（2026-11-30 用户确认）。

地图参考图应为覆盖完整场地的俯视图或场地图/CAD，能辨认区域边界、洞、起伏通道和战略点。图上标明坐标原点与 x/y 正方向；有透视的现场照片应另配俯视图或校正图。图像供人工确认几何和标点，不代替数值坐标：点坐标、多边形顶点和标定数据仍须以米填写。若只能给像素坐标，另提供图上已知长度以换算为米。

图上最好标出 region 边界和名称、home 点、巡逻点、前哨点、每个洞的中心与两侧点、每条起伏通道的两侧点。图面标注可带点 ID，方便逐项对应点表；这些 ID/坐标仍以点表为准。

| 输入 | 由用户填写的内容 | 所属配置 |
| --- | --- | --- |
| 地图类型 | `map_type: UC|UL|unofficial_mystery` | 运行参数 |
| 是否过洞 | `enable_tunnel: true|false` | 运行参数 |
| 资源开关 | `resources` 两项：`monitor_ammo`、`remote_ammo`；每张地图显式写出，可改 | map profile |
| 增益点开关 | `enable_outpost`（前哨）、`enable_base_gain`（基地增益点）、`enable_fortress_gain`（堡垒增益点）：UC 开，UL 关，神秘地图未知 | map profile |
| 阵营 | `own_team: red|blue`；A 按此值转换操作手场地坐标 | 部署选择 |
| 地图参考图 | 完整场地俯视图；在图上标出坐标原点和 x/y 正方向 | map profile |
| 坐标框架 | x/y 单位为米、原点在图上的位置、x/y 正方向 | map profile |
| 区域 | 每个 region 的名称和一个或多个多边形；不同 region 的多边形不得重叠 | map profile |
| 点表 | 六张完整且独立的表；每个点填写 `id`、`property`、`xy` 和 `region` | `map_type` + `enable_tunnel` |
| 战略点用途 | 每个点的 `property`：home、patrol、retake、outpost 或六种增益点用途名，由用户逐点填写 | 所选点表 |
| 场地坐标红蓝转换 | `enable_red_blue_calibration`：控制 A 是否按 `own_team` 与 UC `28×15` 转换场地坐标（含操作手目标及队友/敌方位置），与 map 标定无关；UC/UL 开启，神秘非官方地图关闭 | map profile |
| 官方图到 map 标定 | `enable_official_to_map_calibration`；对齐 27BT_UC `nav_to_field.enabled` 未标定停车门控，UC/UL 开启，神秘地图未填表时保持关闭、启用时改为开启并填恒等变换 | map profile |
| 标定样本 | 可选。填了就是 2 到 6 条，每条是同一洞的洞名、官方图中心坐标和实地 map 中心坐标；只是离线标定工具的输入 | map profile，独立于点表 |
| 坐标变换 | 解出的 Nav2 `map` 到官方图（`decision`）的相似变换（与 27BT-UC 同方向）：缩放、旋转角、平移。UC/UL 必须有；没做实地标定时填不变换 | map profile |
| 洞与起伏点 | 各自点表按该哨兵构型填写需要的通道；洞的中心与两侧对正点写在洞记录里，起伏通道的两个侧点写在起伏记录里，它们的 region 都由人工填写 | 点表 |
| 直接跨区 | 每张点表中不触发洞/起伏流程而直接普通导航的 region 对；适用时将同侧 low↔high 明确列入 | 所选点表 |

配置规则不替用户决定某个点属于哪个 region、哪个点是 home、巡逻点有哪些、哪些洞/起伏存在或哪些区域可直接导航；这些全部来自上表的人工输入。UC/UL profile 固定启用两类标定，神秘地图关闭红蓝转换、未填表时保持 `enable_official_to_map_calibration=false`（未标定停车）并在启用时改 `true` + 恒等变换；UC 启用前哨，UL 与神秘地图关闭前哨。UC 的两项资源开关全开，UL 全关；神秘地图的资源开关未知。基地增益点和堡垒增益点两个开关（2026-11-30 用户要求加上）UC 打开、UL 关闭，神秘地图未知。

区域不设 priority。同一 region 可以有多个多边形；不同 region 的多边形不得重叠，一个位置落在哪个 region 的多边形里就属于哪个 region。

地图图像和各类数值坐标都需要明确以米为单位的原点与轴向。地图总宽、高不是必填输入；只有在用户提供像素坐标而不是米制坐标时，才需额外给出图像比例或已知长度。UC/UL 点表坐标与 region 多边形使用官方图坐标系（UC 即红方基准 28×15 m 场地坐标）；红蓝两局共用同一份 map 变换，它由离线标定工具解出、写在 profile 里。

统一地图数据包包含：

- 五张图像：UC 官方图、UC 实地 map、UL 官方图、UL 实地 map、神秘非官方地图图像。神秘地图图像标出点表中的点 ID/性质；该图区域多边形由你确定并填写。
- UC、UL 与神秘非官方地图各自的坐标框架、区域名称和多边形；直接跨区关系属于各自的六张点表。
- UC 的区域划分以 27BT-UC 的区域图 `rmuc2027-region-map` 及其分区文件 `rmuc2027-region-partition.yaml` 为准（2026-11-30 用户确认的修订版：左下缺口竖线以西整块属 own_low，远端洞靠高地的一半属高地侧，角上的高地块属高地侧，中央两个小岛和两条细缝属 mid）。BBT 的 `maps.yaml` 里 UC 的区域多边形与它逐点一致；换区域先改那张图，再同步到这里。
- UC 过洞表的点表（2026-11-30 用户确认）：原有 7 个点，home 100；patrol 28、40、70、101（按此顺序巡逻）；retake 30；outpost 114。坐标与 27BT-UC 点表一致，其余 32 个点不进入 BBT。另加 6 个增益点（见下一条）。
- UC 过洞表和不过洞表是两张独立的表：除 home 点外，其余点都不同（2026-11-30 用户确认）。UC 过洞表没有直接跨区关系，跨区必须走洞（2026-11-30 用户确认）。
- UC 不过洞表的点表（2026-12-01 用户确认）：从过洞表去掉 mid 的点，留下 100、205、207、210、212，再加用户从 own_low 候选点里挑的 8 个点。ID 301 起是暂定的，可改。

  | 用途 | 点（ID，坐标），patrol 按巡逻顺序 |
  | --- | --- |
  | home | 100（2.61、1.52） |
  | patrol | 301（9.51、10.81）、302（8.56、9.72）、303（6.27、9.06）、304（8.48、8.32）、305（9.17、4.73）、306（7.23、4.30） |
  | retake | 307（8.68、4.16） |
  | outpost | 308（10.12、11.76） |
  | 增益点 | 205 己方堡垒（6.571、7.5）、210 己方基地（3.95、8.0）；207、212 在对方低区，按用户要求保留，但不过洞到不了 |

  以上除 207、212 外都在 own_low。前哨增益点在 mid，这张表里没有。`tunnels: []`；`direct_region_pairs` 待用户提供。

- UC 不过洞表的起伏通道（2026-12-01 用户确认）。官方场地有两条起伏路段，在各自的公路靠围栏一侧（RMUC 2027 规则手册 V1.0.0，PDF 第 58、59 页；形状取自 27BT-UC 仿真场地配置）：己方 x 5.21–7.61、y 0–2.09，骑在 own_low 和 mid 的分界线上；对方是它的中心对称。每条通道的两个对正点与起伏路段的中心对称，各离起伏 1 米，都在公路平台上：

  | 通道 | 连接 | 一侧 | 另一侧 |
  | --- | --- | --- | --- |
  | A | own_low ↔ mid | (4.21、1.05) own_low | (8.61、1.05) mid |
  | B | mid ↔ enemy_low | (19.39、13.95) mid | (23.79、13.95) enemy_low |

  通道 ID 的写法见下一条。`direct_region_pairs`：own_low ↔ own_high、enemy_low ↔ enemy_high（2026-12-01 用户确认）。两条通道的记录：

  ```yaml
  rough_crossings:
    - id: own_road_bumps
      corners: [[5.21, 2.09], [7.61, 2.09], [7.61, 0.0], [5.21, 0.0]]
      center: [6.41, 1.045]
      align:
        - {p: [4.21, 1.05], region: own_low}   # A01
        - {p: [8.61, 1.05], region: mid}       # A02
    - id: enemy_road_bumps
      corners: [[22.79, 12.91], [20.39, 12.91], [20.39, 15.0], [22.79, 15.0]]
      center: [21.59, 13.955]
      align:
        - {p: [19.39, 13.95], region: mid}     # A03
        - {p: [23.79, 13.95], region: enemy_low}  # A04
  ```
- 洞和起伏通道的 ID（2026-12-01 用户确认）：都用名字，洞怎么来起伏就怎么来。两个工作区现有的 6 条洞本来就只用名字区分（own_road_tunnel、own_near_tunnel、own_far_tunnel、enemy_road_tunnel、enemy_near_tunnel、enemy_far_tunnel），本文记录里的 `id` 就填这个名字；对正点编号写在对正点的注释里，27BT-UC 的过洞表用的是 A01–A12。起伏通道在不过洞表里，对正点从 A01 重新编。
- UC/UL 地图级标定开关和 tunnel center 样本。神秘非官方地图两种标定均关闭。
- 六张完整点表：UC 过洞、UC 不过洞、UL 过洞、UL 不过洞、神秘地图过洞、神秘地图不过洞。每张表包含其全部点和通道数据，不从其他表继承点。
- 每个点具有 `id`、`property`、`xy` 和用户填写的 `region`；`id` 是 D→B Action 所用的整数点 ID，在单张表内唯一；六张互斥表之间可复用编号。洞中心和洞的两侧对正点不是点表里的点，它们连同坐标写在洞记录里。
- 点是什么由它自己的 `property` 决定，取值为 home、patrol、retake、outpost 或六种增益点用途名（见下一条）；每张点表恰好一个 home 点，不另设按用途列出点 ID 的清单。每张点表自身包含这些点、洞和起伏定义及直接跨区关系列表。洞记录把洞名、折叠区四角、洞中心坐标和两侧对正点（各带坐标与所服务的 region）放在同一记录中，不引用点表 ID；起伏记录格式同洞记录，同样不引用点表 ID。
- 增益点（2026-11-30 用户确认 6 个都加）：写法和两个工作区一样，一个点只有一个用途名，不用子字段；用途名里带上是哪个增益点、在哪一侧。own、enemy 只指位置，能不能用看那处阵地是不是由我方完全控制（2.5 节）。UC 过洞表加入 27BT-UC 的 6 个增益点，坐标与 27BT-UC 点表一致：

  | 增益点 | 己方 | 对方 |
  | --- | --- | --- |
  | 前哨 | 201，`own_outpost_gain`（11.15、4.43，mid） | 203，`enemy_outpost_gain`（16.85、10.57，mid） |
  | 堡垒 | 205，`own_fortress_gain`（6.571、7.5，own_low） | 207，`enemy_fortress_gain`（21.429、7.5，enemy_low） |
  | 基地 | 210，`own_base_gain`（3.95、8.0，own_low） | 212，`enemy_base_gain`（24.05、7.0，enemy_low） |

  现在只有己方前哨增益点有规则（缺弹时去补给，2.5 节）；基地和堡垒增益点只放进点表、只留开关，没有规则。
- `enable_outpost=true` 仅用于 UC，UC 过洞与不过洞两张表都提供前哨点；UL 与神秘地图设置为 false，其四张点表没有前哨点。
- 起伏通道和 `direct_region_pairs` 都属于所选点表，六张表分别维护。没有单独的起伏开关，表里写了什么就走什么（2026-11-30 用户确认）。

区域数据示例：

```yaml
regions:
  - name: <user_region_name>
    polygons:
      - [[x1, y1], [x2, y2], [x3, y3], ...]
```

点表字段示例（位于所选地图的单张 point table 中）：

```yaml

points:
  - id: <unique_int32_point_id>
    property: <home|patrol|retake|outpost>
    xy: [x, y]
    region: <user_assigned_region>
  - id: 201                                    # 己方前哨增益点
    property: own_outpost_gain
    xy: [11.15, 4.43]
    region: mid

tunnels:
  - id: <tunnel_name>                         # 洞用名字当 ID，如 own_road_tunnel
    corners: [[x, y], [x, y], [x, y], [x, y]]   # 折叠区四角
    center: [x, y]                               # 洞中心
    align:
      - p: [x, y]                                # 一侧对正点
        region: <user_assigned_region>
      - p: [x, y]                                # 另一侧对正点
        region: <user_assigned_region>

rough_crossings:
  - id: <rough_crossing_name>                 # 和洞一样用名字，如 own_road_bumps
    corners: [[x, y], [x, y], [x, y], [x, y]]   # 起伏路段四角
    center: [x, y]                              # 起伏路段中心
    align:
      - p: [x, y]                                # 一侧对正点
        region: <user_assigned_region>
      - p: [x, y]                                # 另一侧对正点
        region: <user_assigned_region>

direct_region_pairs:
  - [<region_a>, <region_b>]
```

`property` 是每个点的用途，取 home、patrol、retake、outpost 或六种增益点用途名之一（`own_outpost_gain`、`enemy_outpost_gain`、`own_fortress_gain`、`enemy_fortress_gain`、`own_base_gain`、`enemy_base_gain`），由用户逐点填写；D 只按 `property` 选点。每张表的所有点、洞记录和起伏记录位于同一个点表配置项中；洞 ID、折叠区四角、洞中心和两侧对正点同属一条洞记录，记录自带这些坐标，不引用 `points` 中的 ID。点本身只在 `points` 中定义一次。标定样本位于地图级 `calibration`，不属于任何点表。

地图图像/点位坐标框架：五张图像均随 `maps.yaml` 配套提供，UC/UL 各包括官方图和实地 map 图，神秘地图图像标注点 ID/性质；所有点坐标与 region 多边形顶点均以米记录。UC/UL 点表坐标和 region 多边形按官方图坐标系记录；实地 map 图的坐标系就是 Nav2 定位使用的 `map` 系，B 用洞中心样本建立 Nav2 `map` 系到官方图坐标系（`decision` 系）的相似变换（与 27BT-UC 同方向），红蓝两局共用同一份。神秘地图不应用红蓝转换，其点表坐标按神秘地图图像采用的坐标框架记录；未填表时保持 `enable_official_to_map_calibration=false`（未标定停车），启用时改 `true` 并填恒等变换。

`tunnel_center_samples` 可以不填。填了就是 2 到 6 条，每条包含一个洞名、该洞中心在官方图中的坐标，以及同一条洞中心在实地 map 中的坐标。它们只用来在离线工具里解出实地 Nav2 `map` 系到官方图坐标系（`decision` 系）的相似变换，解出的变换写在 profile 的 `transform` 里，红蓝两局共用同一份。神秘非官方地图关闭红蓝转换、不提供标定样本，未填表时保持 `enable_official_to_map_calibration=false`（未标定停车），启用时改 `true` 并填恒等变换。样本与过洞/不过洞点表相互独立；它们不能用来生成、筛选或补全任一张点表。

如果地图没有前哨任务，`enable_outpost` 显式为 false，表中没有 `property` 为 retake 或 outpost 的点；这类地图按血弹回家规则和 patrol 点选择移动点。

目前已明确三类地图：`UC`、`UL` 和神秘非官方地图；每类有过洞/不过洞两张点表。输入 `map_type` 和 `enable_tunnel` 即唯一选择一张表。标定开关和 tunnel center 样本只随地图类型选择，不随 `enable_tunnel` 变化，也不依赖所选点表。五张图像、区域和六张点表同处 `maps.yaml`。

| `map_type` | `enable_tunnel` | 选用点表 | 两项标定 | 资源开关 | 前哨 | 基地、堡垒增益点 |
| --- | --- | --- | --- | --- | --- | --- |
| `UC` | `true` | UC 过洞 | 开启 | 全开 | 有 | 有 |
| `UC` | `false` | UC 不过洞 | 开启 | 全开 | 有 | 有 |
| `UL` | `true` | UL 过洞 | 开启 | 全关 | 无 | 无 |
| `UL` | `false` | UL 不过洞 | 开启 | 全关 | 无 | 无 |
| `unofficial_mystery` | `true` | 神秘地图过洞 | 红蓝关；map 未填表关（停车）、启用开+恒等 | 未知 | 无 | 未知 |
| `unofficial_mystery` | `false` | 神秘地图不过洞 | 红蓝关；map 未填表关（停车）、启用开+恒等 | 未知 | 无 | 未知 |

每张点表的洞表使用该地图/构型自己的洞数，可以与其他表不同；不过洞表显式填写 `tunnels: []`。每张点表里洞和起伏只能有一种（2026-11-30 用户确认）：过洞表只有洞、没有起伏，过洞开启时起伏一定关着，哪怕地图上真有起伏；不过洞表没有洞，跨区域只走起伏或直接跨区。一个洞记录把 tunnel ID、洞中心坐标和两个侧对正点（各带坐标与人工填写的 region）放在一起。中心点提供洞内连续通过位置，不判 region。三个坐标共同确定洞的位置与轴线。两侧点不带固定行进方向：从哪一侧 region 出发，就用哪侧点作入口、另一侧点作出口；反向时交换入口和出口，中心点不变。点表不固定洞数或洞名，路由不写死洞坐标。

起伏通道不固定使用任何 region 名称或固定区域配对。没有单独的起伏开关：表里写了起伏记录就走起伏，没写就不走；无起伏时显式填写 `rough_crossings: []`。有起伏时，记录格式和洞一样（2026-12-01 用户确认）：名字、四角、中心、两个对正点（各带坐标与人工填写的 region），不引用点表 ID；B 执行起伏时只用两个对正点。B 从两个对正点的人工 region 得到连接关系；本次路线从哪侧出发，就用该侧点作入口、另一点作出口，反向时交换。点数、区域名称、位置和通道数量都由 profile/点表数据决定，不写入起伏执行算法。起伏执行器依次导航到这两个点，不折叠、不展开。

通行关系由当前选中的完整点表提供：同 region 直接导航；该表 `direct_region_pairs` 中的 region 对直接导航；洞边和起伏边分别由该表的洞记录和起伏通道记录给出。对实际存在同侧 low↔high 直达关系的地图/构型，必须将对应区域对列入该表。其余跨 region 组合没有通行边，不执行。六张表分别定义关系，不从另一表继承。

### 4.2 加载检查

启动时加载所选地图和点表，下面任何一条不满足就不启动（2026-11-30 用户确认）：

1. `map_type` 是三张地图之一，`enable_tunnel` 是 true 或 false。
2. 两项资源开关、前哨开关、基地增益点开关、堡垒增益点开关都显式写了。
3. 所选点表恰好一个 home 点；`property` 只会是 home、patrol、retake、outpost 或六种增益点用途名之一。
4. 每个点落在自己写的 region 里；不同 region 的多边形不重叠。
5. 洞两侧、起伏通道两侧的 region 存在且不同；`direct_region_pairs` 里的 region 存在。
6. 前哨开关开着的地图，每张表都有 retake 点和 outpost 点；关着的地图没有这两种点。增益点开关开着的地图，对应的增益点可以有；关着的地图没有。某张表没有某种增益点时，用到它的规则跳过（UC 不过洞表就没有前哨增益点）。
7. 洞和起伏只能有一种：过洞表的 `rough_crossings` 为空，不过洞表的 `tunnels` 为空。
8. 标定样本可以不填；填了就检查：2 到 6 条，洞名在过洞表里存在。UC 和 UL 必须带 `transform`（缩放、旋转角、平移都是有限数，缩放大于 0）。

B 从所选点表的 region 与通行数据构造图。`enable_tunnel=false` 时选择不过洞表且不建立洞边；`enable_tunnel=true` 时选择过洞表并使用该表的洞边。所选点表声明的起伏边按起伏通行，表里没有就不走。同 region 和 `direct_region_pairs` 是普通导航边。仅有洞边的路线沿用 UC B 规则：优先最少洞数；在当前可行的最少洞数洞中，按本车当前位置到洞中心的距离选择最近者；每次到洞出口后重新按当时位置选择下一洞。只存在一条起伏边路线时，按配置的两侧点确定方向并通过；包含多条起伏边、或洞与起伏边可组合出多条路线时的路线代价/优先规则尚未定义，见第 15 节。若当前表和开关没有可达路线，不执行该跨 region 请求。更换 profile/点表后不沿用旧表连接关系。

地图中的点表坐标与区域多边形都以米记录，UC/UL 使用官方图坐标系。UC/UL 的 profile 打开红蓝标定和官方图到实地 map 标定，并带有解出的相似变换 `transform`，B 直接加载它，红蓝两局共用同一份；洞中心样本只是可选的离线标定输入。神秘非官方地图关闭红蓝转换，未填表时保持 `enable_official_to_map_calibration=false`（未标定停车），启用时改 `true` 并填恒等变换。以上开关由 `map_type` 选出的 profile 决定，不由 `enable_tunnel` 决定。操作手点沿用 A 转换到己方 decision 坐标后交给 B 的既有处理。

区域分类读取 `regions` 中的多边形：位置落在哪个 region 的多边形里就属于哪个 region；每个 region 可有多个多边形，不同 region 的多边形不重叠。region 名称和多边形由各 profile 提供。区域多边形用于分类本车位姿和操作手坐标；点表中普通点及通道侧点的 region 仍由用户手工填写，多边形分类不自动改写点表标签。洞中心不判 region。穿越期间区域保持为起点 region；到达另一侧对正点后更新为终点 region。

运行时只传 `map_type` 与 `enable_tunnel` 两个地图/构型选择参数：先选地图类型，再按是否过洞加载该地图下对应的完整点表。标定开关与样本只按地图类型读取，不随点表切换。操作手点继续沿用现有处理。

## 5. B 的 ROS 接口

B 是独立常驻节点，拥有自己的行为树并以 20 Hz tick。D、A、C 所在的主执行树被重建时，B 当前任务和物理通行事实保持在 B 自己的运行状态中。

### 5.1 D 到 B 的 Action

```text
Goal
  int32   target_point_id
  int32[] route_point_ids

Feedback
  uint8 phase

Result
  (空)
```

`route_point_ids` 按顺序作为导航目标先执行，随后到 `target_point_id`。它们是普通目标点，不是洞 ID 或 terrain ID。当前 BBT 规则只选最终战略点，途经点数组为空；除非决策逻辑另行明确有序导航途经点，否则 D 发送 `route_point_ids=[]`。

| phase | 含义 |
| ---: | --- |
| 0 | 空闲 |
| 1 | 普通导航 |
| 2 | 洞通行，包括模式和折叠/展开等待 |
| 3 | 操作手占用 |

洞关闭时，起伏通行仍按普通导航动作执行并报告 phase 1；本方案不扩展 UC 的 phase 编码。

B 的业务终态只有成功和取消，没有 `FAILED` 终态或 Result 载荷。到达最终决策目标时成功；D 换目标、主动撤销或比赛结束时取消。非法目标点 ID 和途经点 ID 在接收 Goal 时拒绝。B 不提供停车哨兵值。

### 5.2 B 的输入和输出

| 方向 | 名称 | 类型 | 用途 |
| --- | --- | --- | --- |
| 定位→B | `/odom` | `nav_msgs/Odometry` | map 系位姿，用于坐标变换和区域分类 |
| A→B | `/referee/state` | `rm2027_interfaces/RefereeState` | 裁判业务状态及 UC 坐标设计中的操作手目标 |
| B→D | `/sentry_pose` | `nav_msgs/Odometry` | B 按地图标定转换后的本车位姿，decision 坐标系 |
| 电控→B | `/fold_state` | `std_msgs/UInt8` | 0 未知，1 折叠中，2 已折叠，3 展开中，4 已展开 |
| 电控→B | `/chassis_mode` | `std_msgs/UInt8` | 实际底盘模式 |
| B→电控 | `/fold_cmd` | `std_msgs/UInt8` | 0 保持，1 折叠，2 展开 |
| B→电控 | `/chassis_mode_cmd` | `std_msgs/UInt8` | 0 RELAX，1 INDEPENDENT，2 ROTOR，3 FOLLOW |
| B→Nav2 | `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | 普通点、洞入口、操作手点、起伏对正点 |
| B→Nav2 | `/navigate_through_poses` | `nav2_msgs/NavigateThroughPoses` | 一次提交洞中心及出侧对正点 |
| B→D | `/navigation_executor/phase` | `std_msgs/UInt8` | 持续发布执行 phase，与 Action feedback 同义；无活动决策 Goal 时仍发布 |

B 按本文的坐标职责直接从 A 读取 `/referee/state`；BBT 只消费其中裁判业务字段和操作手目标坐标，不消费队友或敌方位置。A 交给 B 的操作手坐标已是己方 decision 坐标，B 不再做红蓝变换，只按选中的 map calibration 转为 Nav2 map 目标。本车 map 位姿由 B 转换后经 `/sentry_pose` 交给 D。B 只使用 Nav2 Action，不使用 `/goal_pose`、`/nav_status`、`/nav_cancel` 或 `/cmd_vel`。取消只针对 B 自己持有的 Nav2 goal handle，不发全局取消话题。

### 5.3 系统间数据流

```mermaid
flowchart LR
  RefBridge[裁判桥接] -->|/referee/summary| A[裁判执行器 A]
  A -->|/referee/state| D[决策 D]
  A -->|/referee/state| B[导航执行器 B]
  D -->|/referee/intent| A
  A -->|/referee/result| D
  A -->|/ref_tx| RefBridge
  D -->|/navigation_executor/navigate Action| B
  B -->|phase feedback, /navigation_executor/phase| D
  B -->|/sentry_pose| D
  Localization[定位] -->|/odom| B
  B -->|/fold_cmd, /chassis_mode_cmd| EC[电控桥]
  EC -->|/fold_state, /chassis_mode| B
  B -->|/navigate_to_pose, /navigate_through_poses Actions| Nav2[Nav2]
  D -->|/aim_executor/intent| C[自瞄执行器 C]
  C -->|/aim_executor/command| Aim[外部自瞄]
  Aim -->|/aim_executor/receipt| C
  C -->|/aim_executor/result| D
```

`/referee/summary`、`/referee/state` 与 A 的裁判请求/结果链沿用 27BT-UC A 接口；A/B/C 通过列出的 ROS 接口与桥、D 或外部设备通信。B 是独立常驻节点，D 的树重建不重建 B。D 的主树驱动裁判与自瞄意图交接；C 节点独立重发自瞄意图直到收到匹配回执。

### 5.4 ROS 端点与消息

| 端点 | 类型 | 发布方 → 订阅方/服务端 | 内容与用途 |
| --- | --- | --- | --- |
| `/referee/summary` | `rm2027_interfaces/RefereeSummary` | 裁判桥 → A | 裁判业务状态快照，包含原始 `map_target_x/y` |
| `/referee/state` | `rm2027_interfaces/RefereeState` | A → D、B | 除原始 `map_target_x/y` 外的宽裁判状态；另含 `has_operator_target`、`operator_target_x/y` 己方 decision 坐标 |
| `/referee/intent` | `rm2027_interfaces/RefereeIntent` | D → A | `request_id`、`operation`、`ammo_amount`、`posture`、`strengthened` |
| `/referee/result` | `rm2027_interfaces/RefereeResult` | A → D | `request_id`、`operation`、`status`、目标/观测值及强化状态；status 为 1 SUCCEEDED 或 2 FAILED |
| `/ref_tx` | `rm2027_interfaces/SentryCommand` | A → 裁判桥 | 累计买弹/回血次数和姿态命令 |
| `/navigation_executor/navigate` | `rm2027_interfaces/action/NavigationTarget` | D → B | Goal: `int32 target_point_id`, `int32[] route_point_ids`; Feedback: `uint8 phase`; Result 为空 |
| `/navigation_executor/phase` | `std_msgs/UInt8` | B → D | 持续发布执行阶段；无活动决策 Goal 时仍发布，phase 语义同 Action feedback |
| `/odom` | `nav_msgs/Odometry` | 定位 → B | Nav2 `map` 坐标系本车位姿 |
| `/sentry_pose` | `nav_msgs/Odometry` | B → D | B 转成 `decision` 坐标系的本车位姿，`header.frame_id=decision` |
| `/fold_state` | `std_msgs/UInt8` | 电控桥 → B | 0 未知、1 折叠中、2 已折叠、3 展开中、4 已展开 |
| `/fold_cmd` | `std_msgs/UInt8` | B → 电控桥 | 0 保持、1 折叠、2 展开；反馈达到目标前每 tick 重发对应命令 |
| `/chassis_mode` | `std_msgs/UInt8` | 电控桥 → B | 当前模式：0 RELAX、1 INDEPENDENT、2 ROTOR、3 FOLLOW |
| `/chassis_mode_cmd` | `std_msgs/UInt8` | B → 电控桥 | 请求模式：0 RELAX、1 INDEPENDENT、2 ROTOR、3 FOLLOW；反馈达到目标前每 tick 重发 |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | B → Nav2 | 普通点、洞入口、操作手点和起伏两侧对正点 |
| `/navigate_through_poses` | `nav2_msgs/action/NavigateThroughPoses` | B → Nav2 | 一次提交 `[洞中心, 出侧对正点]`；中心是连续途经点 |
| `/aim_executor/intent` | `rm2027_interfaces/msg/AimCommand` | D → C | `request_id`, `target_type`, `target_id`, `fire`, `free_fire` |
| `/aim_executor/command` | `rm2027_interfaces/msg/AimCommand` | C → 外部自瞄 | 转发当前自瞄意图 |
| `/aim_executor/receipt` | `rm2027_interfaces/msg/AimReceipt` | 外部自瞄 → C | `request_id`，表示收到对应意图 |
| `/aim_executor/result` | `rm2027_interfaces/msg/AimReceipt` | C → D | 匹配回执的 `request_id`，供 D 关联当前请求 |
| `/aim_executor/has_target`（名称待定） | `std_msgs/Bool`（类型待定） | 外部自瞄 → C | 当前是否有打击目标，只报有无（2026-11-30 新增需求，已暂停） |
| `/gimbal_scan_cmd`（名称待定） | `std_msgs/Float32`（类型待定） | C → 桥 | 让云台转指定角度找目标的角度；桥转发到电控，线协议待定，电控不回反馈（2026-11-30 新增需求，已暂停） |

`RefereeIntent.msg` 字段为 `uint64 request_id`、`uint8 operation`、`uint16 ammo_amount`、`uint8 posture`、`bool strengthened`。`operation`：1 REMOTE_AMMO，2 LOCAL_AMMO，3 REMOTE_HP，4 POSTURE。`ammo_amount` 仅用于 LOCAL_AMMO，必须为正且是 10 的整数倍；`posture` 仅用于 POSTURE，1 进攻、2 防御、3 移动；`strengthened` 仅用于姿态强化。`request_id` 由调用方分配且在树重建后不复用，不下传裁判桥。

`RefereeResult.msg` 字段为 `uint64 request_id`、`uint8 operation`、`uint8 status`、`uint16 target_value`、`uint16 observed_value`、`bool target_strengthened`、`bool observed_strengthened`。status 只有 1 SUCCEEDED 和 2 FAILED；`target_value/observed_value` 按 operation 解释为非远程累计弹量、远程购买累计次数或姿态。结果表示裁判回读是否满足目标，不证明单次请求独立造成了回读变化；也没有单独失败原因字段。

`SentryCommand` 用于 `/ref_tx`，包含 `uint16 buy_bullet_num`、`uint16 remote_buy_bullet_times`、`uint16 remote_buy_hp_times`、`uint8 state`。桥把这四项映射到对应电控/裁判传输字段，不组帧、不重算次数或费用；线缆写入成功不是购买成功回执。

```text
# AimCommand.msg
uint64 request_id
int32 target_type
int32 target_id
bool fire
bool free_fire

# AimReceipt.msg
uint64 request_id
```

D 的 AimClient 在四个业务字段变化时生成新的 `request_id` 并发布完整消息；相同内容沿用当前 ID，不重复建立新意图。四个 aim 话题使用 KeepLast(10)、reliable、volatile。C 每 20 ms 重发当前命令及原 ID，收到外部自瞄相同 ID 的 receipt 后停止重发，并向 D 发布一次相同 ID 的 result。新命令替换当前命令，不匹配回执忽略；无匹配 receipt 时持续重发，不增加超时或失败分支。回执只表示收到，不代表命中或射击完成。

### 5.5 节点间逻辑合同

| 发送方 → 接收方 | 已确定的内容 | 返回/反馈 |
| --- | --- | --- |
| D → A | `/referee/intent`：一次裁判采购或姿态请求；A 不替 D 选择战术目标 | `/referee/result` 按 `request_id` 关联 SUCCEEDED/FAILED |
| D → B | `/navigation_executor/navigate`：最终点 ID 与有序途经点 ID | Action feedback 的 `phase`；最终点到达为 SUCCEEDED，替换/撤销/比赛结束的旧 Goal 为 CANCELED；Result 为空 |
| D → C | `/aim_executor/intent`：目标类型、目标 ID、开火与自由选敌意图 | `/aim_executor/result` 回报被外部自瞄接收的 request ID；不代表命中或任务完成 |
| A → D、B | `/referee/state`：裁判业务状态及操作手目标；B 用坐标，D 不把它当自主点 ID | 状态持续发布；不另设操作手目标回执 |
| B → D | 转换后的本车位姿与执行 phase | D 用位姿选择目标；用 phase 处理过洞阶段意图 |
| B ↔ 电控 | B 发模式、折叠/展开命令；读取实际模式和机构状态 | 按 `/chassis_mode` 与 `/fold_state` 反馈推进对应执行节点 |
| B ↔ Nav2 | B 发送普通目标或洞连续途经姿态目标 | Nav2 Action 的 goal/result/cancel 由 B 的 goal handle 管理 |
| C ↔ 外部自瞄 | 当前 `AimCommand` 与 `AimReceipt`；自瞄回报有无打击目标（2026-11-30 新增，话题待定，已暂停） | 按 `request_id` 匹配；receipt 只确认收到 |
| C → 桥 → 电控 | 让云台转指定角度找目标的角度指令（2026-11-30 新增，线协议待定，已暂停） | 电控不回反馈；C 只看自瞄的有无目标回报 |

`RefereeState` 的地图/位置字段中，D 不读取、不依赖队友位置 `heavy_x/y`、`standard_3_x/y`、`standard_4_x/y`，也不读取、不依赖敌方位置 `enemy_x/y[4]`。D 需要比赛阶段、己方 HP/弹量/资源、前哨状态和购买资格等裁判业务状态；A 的宽消息即使包含位置，保底 D 仍不使用它们。B 读取 `referee_alive`、`game_progress`、`out_of_combat` 和操作手目标字段。C 读取己方当前血量、上限血量和 `out_of_combat`，只用于掉血后找目标（2026-11-30 新增，该功能暂停，见第 15 节第 12 项）。B、C 与 D 均不需要队友/敌方位置来完成保底导航决策。

#### `/referee/state` 的消费范围

| 消费者 | 使用的数据 | 忽略的数据 |
| --- | --- | --- |
| D | 比赛阶段、己方 HP/弹量/资源、前哨状态、购买资格等决策所需裁判业务状态 | 队友和敌方坐标，包括 `heavy_x/y`、`standard_3_x/y`、`standard_4_x/y`、`enemy_x/y[4]`；操作手坐标不作为自主点 ID |
| B | `referee_alive`、`game_progress`、`out_of_combat`、操作手目标存在标志与坐标 | 队友和敌方坐标 |
| C | 己方当前血量、上限血量、`out_of_combat`（掉血后找目标用，2026-11-30 新增；该功能暂停，见第 15 节第 12 项） | 队友和敌方坐标、其余业务字段 |

## 6. 区域路由与过洞开关

`enable_tunnel` 是必填运行参数。它与 `map_type` 一起选择六张完整点表之一；每张表分别维护点、洞或起伏通道（只能有一种）和直接跨区关系，表里写了什么就走什么。

### 6.1 过洞开启

`enable_tunnel=true` 时，B 只读取该地图过洞表中的洞边；`enable_tunnel=false` 时只读取不过洞表且不建立洞边。每张表里洞和起伏只能有一种，所以不存在洞和起伏混合的路线。候选路线按通行段最少优先；段数相同时，洞候选取本车当前位置到下一洞中心最近的（沿用 UC 规则），起伏候选取到入口侧点最近的；每个通行段完成后按当前位置重新选下一段（2026-11-30 用户确认，洞和起伏用同一条规则）。没有可行路线时不改走未配置的跨区域导航。

每个洞完成后更新到出口对正点的 region，再根据当前位姿和最终目标在当前所选点表上重选剩余路线。洞的位置与几何轴线由两侧对正点和中心点坐标决定；连接 region 由两侧点的人工标签决定。本次行进方向由出发 region 决定，不由点表顺序决定。区域间可能经过哪些中间 region 不在算法中写死；改变 `map_type` 或 `enable_tunnel` 后，路由使用新选择的完整点表。

### 6.2 过洞关闭

`enable_tunnel=false` 时加载不过洞点表，不进入洞路由、不选择洞、不提交洞用 `NavigateThroughPoses`、不发折叠或展开命令。该表中的起伏边按起伏执行器通行。同 region 和当前表的 `direct_region_pairs` 按普通导航处理。没有配置可用通行关系的跨 region 请求不执行。

| 当前点表 | 可用通行关系 |
| --- | --- |
| 同 region | 普通导航 |
| 当前点表 `direct_region_pairs` 中的 region 对 | 普通导航，不触发洞或起伏流程 |
| `enable_tunnel=true` 且过洞点表含该洞连接 | 按洞执行器通行 |
| 当前表含起伏连接 | 按起伏执行器通行 |
| 其他跨 region 关系 | 不执行，不提交导航目标 |

不按 region 名称推断地图之间的对应关系或通行关系。`enable_tunnel` 只选择该地图内的一张点表，不更改地图级标定。两张表都是该构型的完整点表；过洞表可包含洞记录，不过洞表的 `tunnels` 必须为空；两张表都可包含按地图开关门控的起伏记录。

对不在通行表中的关系，B 不提交 Nav2 目标，不报告最终点成功；按 UC Action 仅成功/取消的约定，当前请求保持 RUNNING，直到 D 取消或用新 Goal 替换。不会生成额外失败终态。

## 7. B 的执行流程

### 7.1 普通导航与决策途经点

对同 region 目标，B 使用 `NavigateToPose` 导航至最终目标。D 提供的每个 `route_point_id` 也各自作为一个普通 `NavigateToPose` 目标，按顺序到达，最后执行 `target_point_id`。region 图中的直接边不触发地形子树；被选路线的下一个洞/起伏入口或最终目标作为普通导航目标。普通导航由外部 Nav2 规划和执行；B 不计算速度，也不添加普通路径审核或中途停靠。

### 7.2 过洞

开局由电控设置 ROTOR。每个洞按以下顺序执行：

1. 保持 ROTOR，使用绑定到出发区域的对正点调用 `NavigateToPose`。
2. 入口导航成功后，持续请求 FOLLOW（模式 3），直到 `/chassis_mode` 回报 FOLLOW。
3. 持续请求折叠，直到 `/fold_state` 回报已折叠（状态 2）。
4. 一次提交 `NavigateThroughPoses`，位姿顺序为 `[洞中心, 出侧对正点]`。洞中心是连续通过的中间位，不单独停车或产生完成结果。每个洞都必须配置中心和两侧对正点。
5. 穿越导航成功后，持续请求展开，直到 `/fold_state` 回报已展开（状态 4）。
6. 持续请求 ROTOR（模式 2），直到 `/chassis_mode` 回报 ROTOR。
7. 更新到出发侧的另一侧区域；继续路由剩余洞，最后导航到原始目标。

模式和机构命令在反馈达到目标前按 B 树 tick 持续发送；达到后继续下一节点。导航 SUCCESS 即该段到点，不额外等待停稳。过洞期间冻结当前区域角色，出口成功后一次更新。

穿越一旦开始，当前洞执行到出侧对正点、展开和 ROTOR 确认后才切换到新任务；新决策目标或人工坐标不会使已提交穿越掉头。普通导航目标替换时，只取消 B 自己持有的旧 Nav2 goal handle。决策 Action 的替换/取消语义见第 9 节。

### 7.3 起伏通行

当路由选中一条起伏边时触发。B 根据起点 region 从该通道的两个对正点中选择入口和出口：

1. 以 `NavigateToPose` 到入侧起伏对正点。
2. 入口段成功后，持续请求 FOLLOW（模式 3），直到 `/chassis_mode` 回报 FOLLOW。
3. 以 `NavigateToPose` 到出侧起伏对正点。
4. 出侧段成功后，持续请求 ROTOR（模式 2），直到 `/chassis_mode` 回报 ROTOR。
5. 更新到出侧 region，继续到原始目标。

该流程是与过洞执行器并列的 B 子树/执行分支。两侧对正点按各自人工 region 绑定，点表顺序不定义通行方向；反向通行时交换入口和出口。流程使用 FOLLOW 通过起伏，结束后恢复 ROTOR；不折叠、不展开，不调用洞用 `NavigateThroughPoses`，不因地图区域名称、坐标轴方向或通道位置改变而改动执行代码。

起伏执行器与过洞执行器一样由行为树节点分步推进；运行进度存在 B 的跨帧执行数据中，不另建业务阶段状态机。

## 8. 操作手坐标接管

操作手输入是坐标，不是点表 ID。B 从 A 的 `/referee/state` 读取 `referee_alive`、`has_operator_target` 和 `operator_target_x/y`；A 在官方坐标中先判断原始 `(0,0)` 无目标，再按 `own_team` 转成己方 decision 坐标。B 不做红蓝变换，只按地图坐标处理将目标变为 Nav2 map 目标。操作手坐标与本车转换位姿共用区域分类过程。

A 按原始 `map_target_x/y` 是否为 `(0,0)` 产生 `has_operator_target`，再将有效坐标按 `own_team` 转成己方 decision 坐标。B 收到 `has_operator_target=false` 时不建立人工任务；收到目标时仅在 `referee_alive == 1` 且坐标不同于上次记录时建立/替换任务。相同坐标是裁判重发，不建立新任务。上次坐标和当前任务分开保存；释放任务不清除上次坐标。B 不从变换后坐标推导有效性。比赛不进行时，B 清除人工任务；坐标去重记录跨比赛保留，仅在 A 报无操作手目标（`referee_alive=true && has_operator_target=false`）时清除。

人工任务优先于 D 的自主目标；人工任务期间只保留最新的决策目标。若 D 替换其 Action Goal，旧 Goal 取消，新 Goal 保持 RUNNING 并暂存。新人工坐标替换当前人工任务。人工任务没有固定过期时间；只有不同的新坐标替换它，或最终人工目标到达后连续脱战满 10 秒才交还给最新决策目标。到达人工点不向 D 报告决策成功。

接收新坐标时：

- 洞外：替换当前目标，并取消 B 自己的旧导航 goal。
- 已提交洞穿越：保存最新坐标，先完成本洞到出侧、展开、ROTOR 确认，再执行新坐标。
- 已提交起伏通行：按同一“完成当前通行后处理新任务”的方式，先到出侧起伏对正点并恢复 ROTOR，再处理最新目标；不折叠。

到达最终人工目标后，根据裁判 `out_of_combat` 连续累计 10 秒；期间再次交战则清零。没有 60 秒或其他操作手任务超时。新坐标到来时清除原到达/脱战计时。

操作手坐标与自主目标共用同一套路由表：根据所选地图和 `enable_tunnel` 选出的点表进行路由。人工目标不吸附到点表 ID。

## 9. 业务 Action 和等待语义

B 的一次导航 Action 只有成功与取消两种终态：

- D 的最终目标点到达后，Action SUCCEEDED。
- D 替换目标、主动撤销或比赛结束时，Action CANCELED。
- 人工占用、普通导航、洞流程、起伏流程以及模式/机构反馈等待期间，Action 保持 RUNNING。
- 非法目标 ID 在 Action 接收阶段 REJECT；这不产生已接受 Goal 的 FAILED 终态。
- 不增加 FAILED 业务终态、失败原因字段、超时、重试次数、冷却时间、备用路线或自动停止行为。

过洞期间 phase 为 2，D 沿 UC B 设计在该 phase 抑制开火意图。起伏流程使用普通 `NavigateToPose`，保持 phase 1；本方案不扩展 UC 的 phase 编码。

D 替换导航目标时，旧 B Action Goal 进入 CANCELED，新 Goal 成为 B 当前请求。人工占用或已提交洞/起伏通行期间，新 Goal 可保持 RUNNING 并由 B 暂存；物理通行完成后 B 执行最新目标。B 取消普通 Nav2 导航时仅取消自己的 goal handle。D 显式取消时一样处理：Action 立刻按取消结束，B 把最新目标记下，已提交的洞或起伏走到出口、恢复 ROTOR 后再执行（沿用 27BT-UC 的做法，2026-11-30 用户确认）。

没有可用通行关系时，B 不发送 Nav2 目标且不报告成功，当前业务 Action 保持 RUNNING，有活动决策目标时 phase 保持 1（对齐 27BT-UC；无目标或 Standby 时为 0）。Nav2 只有成功和执行中两种情况，没有失败；B 不设 FAILED 终态，不重试，不自行放弃任务（沿用 27BT-UC，2026-11-30 用户确认）。

## 10. B 的行为树和运行状态

B 持有独立树。控制流程沿用 UC 的 ReactiveSequence、ReactiveFallback、Sequence 和 ForceFailure：树负责表达比赛门控、人工优先级、路由选择和执行顺序；跨 tick 导航、通行与反馈等待使用 StatefulActionNode。

```text
ReactiveSequence(BRoot)
├─ ReadNavInputs
└─ ReactiveFallback(MatchOrStandby)
   ├─ ReactiveSequence(InMatch)
   │  ├─ IsMatchRunning
   │  ├─ ObserveOperator
   │  ├─ ReactiveFallback(OperatorOrDecisionTarget)
   │  │  ├─ Sequence(OperatorTask)
   │  │  │  ├─ HasOperatorTask
   │  │  │  └─ ReactiveFallback(ReleaseOrKeep)
   │  │  │     ├─ ForceFailure(Sequence): OperatorClearDue → ConsumeOperator
   │  │  │     └─ Sequence: HasOperatorTask → SelectOperatorTarget
   │  │  └─ Sequence(DecisionTask): SelectDecisionTarget
   │  └─ ReactiveFallback(RouteAndExecute)
   │     ├─ SelectConfiguredRegionRoute
   │     ├─ TunnelEdge → TunnelTransaction
   │     ├─ RoughEdge → RoughTransaction
   │     ├─ DirectEdge → NavigateToNextRouteAnchorOrTarget
   │     └─ UnsupportedPair → remain RUNNING without a navigation request
   └─ Standby
```

`TunnelTransaction` 沿 `PrepareTunnel → NavigateEntry → SetFollow → RequestFold → TraverseTunnel → RequestUnfold → SetRotor → CompleteTunnel` 组织。`RoughTransaction` 使用 `PrepareRough → NavigateRoughEntry → SetFollow → NavigateRoughExit → SetRotor → CompleteRough`，不包含折叠或展开节点。

运行事实由 B 持有，不放在树节点对象成员中：当前区域（含通行期间冻结标记）、当前人工任务及人工点到达/脱战计时、与当前任务分开的上次操作手坐标、最新待执行决策 Goal、决策途经点游标、当前 Nav2 goal handle、当前洞事务及进度、当前起伏通行事务及进度。状态表达物理/任务事实，不以独立业务阶段状态机控制执行。

| BT 节点类别 | 节点 | 用途 |
| --- | --- | --- |
| `SyncActionNode` | `ReadNavInputs`、`ObserveOperator`、`PrepareTunnel/Rough`、`CompleteTunnel/Rough`、`ConsumeOperator`、`Select*Target` | 更新一次性输入/运行事实或选定本段任务 |
| `StatefulActionNode` | `NavigateToPose`、`NavigateThroughPoses`、`SetFollow`、`SetRotor`、`RequestFold`、`RequestUnfold` | 跨 tick 等待 Nav2 Action 结果或电控反馈 |
| `Condition` | `IsMatchRunning`、`HasOperatorTask`、`OperatorClearDue`、`NeedsTunnel/Rough`、`Folded`、`Unfolded` | 判定并选择树分支 |
| 控制节点 | `ReactiveSequence`、`ReactiveFallback`、有记忆的 `Sequence`、`ForceFailure` | 表达比赛门控、人工优先级及单次跨洞/起伏的顺序 |

`ObserveOperator` 只更新人工目标到达状态和连续脱战计时，不重新发送导航目标。`ForceFailure` 包住人工任务释放分支：计时满足后清除人工任务，再让本 tick 的 fallback 继续落到最新决策目标。

## 11. 车辆开始、比赛待机与执行边界

开局底盘 ROTOR 由电控设置。比赛进行时 B 推进自己的目标及通行树；比赛不进行时走 Standby，取消 B 自己的活动导航。比赛结束的决策 Action 按 UC 约定取消。B 不发零速度，不发送速度指令，也不主动展开折叠机构。

过洞阶段按设计控制 FOLLOW、折叠、穿越、展开、ROTOR；起伏阶段切换 FOLLOW 后通过两侧对正点，再恢复 ROTOR，不折叠。到达任何单段导航目标以 Nav2 Action 成功为准。

## 12. 用户新增要求与 UC 方案差异

除本节列出的变化，B 执行职责、Action 语义、普通导航、过洞节点顺序、人工任务规则、phase、区域冻结、运行数据归属和无超时/重试/FAILED 终态均沿用 UC B 导航执行器设计。

| 项目 | UC B 设计 | BBT 方案 |
| --- | --- | --- |
| 地图和点表 | 该版列出固定几何配置布局 | 几何数据与数量均由地图配置提供；更换地图不改决策规则 |
| 点表选择 | UC 当前几何配置 | `map_type` 与 `enable_tunnel` 两个参数选择 UC/UL/神秘地图的过洞/不过洞六张独立点表；地图只在启动时选择，换地图重启整套运行 |
| 资源开关 | 该版按 UC 规则写死 | 规则骨架共用，由地图 profile 的 `resources` 两项、`enable_outpost`、`enable_base_gain`、`enable_fortress_gain` 开关决定：UC 有前哨增益点补给和远程兑换，UL 只有补给区回血；决策只读开关，不按地图名分支（2.2 节） |
| 无前哨地图 | 该版没有本方案的 profile 开关 | `enable_outpost` 关闭时不选 retake/outpost，资源优先级之后按该图巡逻规则运行 |
| 前哨任务 | 该版没有本方案的前哨触发条件 | 按 2.3 节：己方前哨血量为 0 或控制码不是 0 时去 retake 点，对方前哨控制码不是 0 时去 outpost 点，己方优先 |
| 开局 | UC 决策带固定开局（先导航 136、153，到位后让自瞄打对面前哨） | BBT 不设固定开局，比赛开始即按 2.1 节选目标；打前哨只在到达 retake 点、outpost 点后指定 |
| 前哨任务的开火 | UC 固定开局到位后指定打对面前哨 | 到 retake 点、outpost 点后优先打前哨；打前哨期间本车掉血超过待定比例时改为自由开火（2.6 节） |
| 掉血后找不到目标 | 该版没有 | 掉血超过待定比例、未脱战且自瞄无目标时，C 经桥给电控发角度让云台转过去找，直到自瞄有目标；已暂停，等看过自瞄源码后再定，线协议待定 |
| 场地坐标 | 示例采用固定 28×15 | 每图自定米制坐标原点和轴向；总宽高不作为必填输入 |
| 地图标定 | 使用 UC B 的标定变换 | UC/UL 使用地图级 tunnel ID 与同洞中心坐标样本，神秘地图关闭红蓝转换，map 标定未填表关（停车）、启用时开并填恒等变换；样本独立于点表 |
| 过洞 | 跨区按 tunnel graph，最少洞数优先；同为最少洞数时按当前位置到洞中心距离选择下一洞 | `enable_tunnel` 直接选择该地图的过洞或不过洞完整点表 |
| 洞与点表 | 该版列出当前洞配置 | 六张完整点表同放一份地图数据中；各表含点 id/property/xy/region 及洞/起伏定义 |
| 起伏通行 | 本方案新增 | 只出现在不过洞表里（洞和起伏二选一）；每条只提供两个带人工 region 的侧点，执行时切 FOLLOW 通过并恢复 ROTOR，不折叠 |
| 区域连接 | UC 使用当前图的 region 和洞关系 | region 多边形由地图 profile 提供；洞边、起伏边和直接通行关系由所选点表提供，不写入 UC 当前图的区域名或拓扑 |
| 操作手坐标 | UC 后续草案由 A 转成 decision 坐标 | B 延续该行为，不增加坐标声明或二次红蓝变换 |
| A 的宽字段 | A 向 D 发布宽裁判状态 | 保留 UC 的宽字段接口；D 可接收宽消息但不读取或依赖队友/敌方位置，B 接收操作手目标，D 从 B 接收本车转换位姿 |

此处的“不执行”表示不向 Nav2 提交目标、不把该请求误当成功；Action 按 UC 既有成功/取消合同保持 RUNNING，直到被取消或替换。

**工程结构约束（2026-12-15 所有者要求）**：决策与桥接代码包（`bbt_decide`、`ros2_libxr`）及工具目录内不得包含测试代码；本仓库不携带测试，如需要验证另行独立组织，不混入决策源码树。

## 13. 不纳入本方案的附加设施

方案严格止于上述业务和执行流程，不增加定位质量评分、定位等待/过期门槛、传感器数据时效门槛、导航失败超时、自动重试、冷却、备用路线、自动停车或速度覆盖、折叠超时、地图切换自动恢复、仿真/实车安全守卫等设施。

## 14. 方案验收场景

以下是该设计要求的行为核对，不表示已实现或已通过测试：

- 提供 `map_type` 和 `enable_tunnel` 后，选择结果严格按第 4 节六行映射；不读取其他地图或构型选择参数。
- D 与 B 收到相同的 `map_type`、`enable_tunnel`，分别从同一张表读取各点的用途和几何；切换地图后巡逻环显式变成新表的巡逻顺序。
- UC/UL 的 profile 带解出的相似变换，切换 `enable_tunnel` 不改变它；洞中心样本是可选的离线标定输入，填了就检查条数和洞名。神秘地图不执行红蓝转换；未填表时保持 `enable_official_to_map_calibration=false`（未标定停车），启用时改为 `true` 并填恒等变换。
- `enable_tunnel=true` 时，读取该地图的过洞点表，洞入口、中心和出口来自该表，按设计中的 FOLLOW、折叠、中心/出口、展开、ROTOR 顺序执行。
- `enable_tunnel=false` 时，选择不过洞点表，不运行洞树、不发送洞多位姿 Action、不发折叠/展开命令。
- 表里没有起伏记录时不走起伏，通道表为空；有起伏记录时按配置的两个带人工 region 的对正点双向通行，执行期间为 FOLLOW，结束后恢复 ROTOR，不折叠。
- `enable_tunnel=false` 时使用所选地图的不过洞点表；该表若配置起伏边则按起伏流程执行，`direct_region_pairs` 中的跨 region 只作普通导航，不触发地形子树。
- 同侧 low↔high 仅在对应表的 `direct_region_pairs` 中声明后才普通导航。
- 关闭洞时，通行表外的跨区域目标没有 Nav2 请求，且不报告到达成功。
- 决策 `route_point_ids` 按顺序逐个作为普通目标执行，随后执行最终点。
- 人工坐标优先于自主目标；洞或起伏通行已开始后，新任务在当前通行到出侧后处理。
- B 取消只针对自己持有的 Nav2 goal；目标到达与通行反馈按 UC 的 Action/phase 语义返回。
- 行为树和执行事实由独立 B 持有；D 重建不丢失 B 当前任务。
- 己方前哨血量为 0 或控制码不是 0 时，D 的目标是 retake 点（血量为 0 且控制码为 0 时也去）；对方前哨控制码不是 0 时目标是 outpost 点；两者同时成立时先 retake；前哨状态未知时不选这两类点；`enable_outpost=false` 时不选这两类点。
- 巡逻、回家和去 retake 点、outpost 点的路上，D 给 C 的是自由开火；B 报告到达后是优先打击前哨（retake 点上 `(2, 0, true, false)`，outpost 点上 `(2, 1, true, false)`）；比赛没进行时不开火。
- UL profile 下不监控弹量、不选前哨点、不发自主购买，回家锁存只按血量。
- 缺血缺弹时：只缺血回 home 点；缺弹时，UC 下本车在中央高地（mid）且有由我方完全控制的前哨阵地就去它的前哨增益点，否则回 home 点；到了补给点换弹补足到 150 发。
- `/referee/intent` 与 `/referee/result` 按 request ID 对应；`/aim_executor/intent` 至外部自瞄匹配 receipt 后只报告接收，不报告命中。
- `/referee/state` 可携带队友/敌方坐标，但 D 不消费它们；B 只消费操作手坐标与裁判生命/阶段/脱战字段。

## 15. 未定义项

以下内容是目前不能从用户已给要求或指定的 27BT-UC B 设计唯一推出的设计决定；在确认前不伪装成已定逻辑，也不加自动保护行为：

1. **坐标与标定公式**：已确认：UC/UL 点表与 region 多边形以官方图坐标系记录（UC 即红方基准场地坐标）；实地 map 坐标系就是 Nav2 `map` 系；神秘地图关闭红蓝转换，未填表时保持 `enable_official_to_map_calibration=false`（未标定停车），启用时改 `true` 并填恒等变换。标定在离线工具里做（2026-11-30 用户确认）：用洞中心对应点解相似变换，旋转加平移、缩放默认为 1，两个点唯一解，三个点及以上最小二乘；解出的变换写进地图 profile，B 直接加载，运行时不拟合。验收阈值沿用 27BT-UC 标定工具的默认值：点残差 0.05 米，留一残差 0.10 米（2026-12-01 用户确认）。神秘地图启用时按恒等变换填 `transform`，其点表坐标与 Nav2 `map` 是否直接重合仍待确认。红蓝部分已确认：map 变换红蓝两局共用同一份；`enable_red_blue_calibration` 控制 A 是否按 UC `28×15` 对场地坐标（含操作手目标及队友/敌方位置）做红蓝转换；操作手目标坐标只在 UC 比赛下发，其他情况裁判系统一直下发 `(0,0)`，A 在任何变换之前判为无目标、不转发。
2. **路由选择**：已定（2026-11-30 用户确认）：每张表里洞和起伏只能有一种，不存在混合路线；候选路线按通行段最少优先，段数相同时洞取下一洞中心最近、起伏取入口侧点最近，每走完一段重新选。
3. **操作手释放边界**：不同坐标替换任务、到点后连续脱战 10 秒释放、比赛外清除人工任务（坐标去重记录跨比赛保留，仅在 A 报无操作手目标时清除）已定。`has_operator_target=false` 不建立新任务，也不清除现有任务；`referee_alive=0` 阻止建立新任务，但不会单独中断现有任务。
4. **取消正在进行的通行**：已定（沿用 27BT-UC，2026-11-30 用户确认）：目标替换、显式取消或新人工坐标在已提交洞/起伏通行期间，Action 立刻按取消结束，B 记下最新目标，当前通行到出口、恢复 ROTOR 后再执行。
5. **Nav2 非成功结果**：已定（2026-11-30 用户确认，与 27BT-UC 一致）：Nav2 只有成功和执行中，没有失败。B 不设 FAILED 终态，不重试，不自行放弃任务。
6. **不可达目标的 phase**：已定（2026-12-14 对齐 27BT-UC 并由用户确认）：没有走法的跨区目标或失定位期间不提交 Nav2 目标，Action 保持 RUNNING，有活动决策目标时 phase 保持 1（无目标或 Standby 时为 0）。
7. **途经点生产**：已定（沿用 27BT-UC，2026-11-30 用户确认）：B 的 `route_point_ids` 接口保留，每个途经点当普通目标逐个走；BBT 决策只产生最终战略点 ID，当前发送空数组。
8. **C 的决策规则**：D 给 C 的意图已定，见第 2.6 节。打前哨期间改为自由开火的规则已定（2.6 节）：从到点起受到的伤害比到点时多 120，“一次受到击打”的算法见 2.6 节（2026-11-30 用户确认）。前哨以外的 `target_type/target_id` 用法未定义。不得根据 RefereeState 中的敌方位置字段自行推导。前哨阵地的控制转化和前哨站重建机制（RMUC 2027 规则手册 V1.0.0，PDF 第 95、97 页）由用户核对后再讨论，讨论前不据此增加决策分支。
9. **地图在线切换**：已定（2026-11-30 用户确认）：地图只在启动时选择，换地图重启整套运行，不做运行中切换。
10. **RefereeState 字段类型**：已定（2026-11-30 用户确认）：`has_operator_target`、`operator_target_x/y` 在 27BT-UC 的消息定义里已经有，类型是 `bool`、`float32`、`float32`，BBT 直接沿用，不新增字段。
11. **复活**：已定（2026-11-30 用户确认）：复活由电控处理，和决策无关；决策不发复活请求，也不需要知道电控用哪种方式。上位机线协议不增加复活指令（27BT-UC 也是这样：`RefereeIntent.operation` 只有 REMOTE_AMMO、LOCAL_AMMO、REMOTE_HP、POSTURE 四种，裁判载荷里没有复活资格字段）。
12. **掉血后找不到目标时的云台搜索**：状态为暂停（2026-11-30 用户决定：等看过自瞄源码后再讨论，在此之前 C 和桥都不改）。已记录的需求：新增话题，由自瞄回报有无打击目标；本车掉血超过一定比例、未处于脱战状态且自瞄没有目标时，C 经桥给电控发角度，电控让云台转这个角度，不回反馈；条件仍在且仍无目标就再发，直到自瞄回报有目标。C 和桥的修改已获用户授权，但暂停期间不实施。恢复讨论时要定：掉血比例（以及是否与打前哨改自由开火的比例相同）、每次转的角度和方向、再发的间隔、找到目标后的处理、过洞中是否不找、判断是否放在 C 里、话题名与消息类型、电控线协议的角度指令。
13. **前哨增益点补给**：已全部确定，见 2.5 节（2026-11-30 用户确认）。

14. **神秘地图的规则**：两项资源开关未知（2026-11-30 用户确认），红蓝处理和地图数据也待定；现按关闭前哨、关闭红蓝转换、`enable_official_to_map_calibration=false`（未填表未标定停车，启用时改 `true` + 恒等变换）填写，有新信息再改。
15. **基地增益点、堡垒增益点**：已定（2026-11-30 用户确认）：只留开关、把点加进点表，现在不定规则。开关 `enable_base_gain`、`enable_fortress_gain`：UC 开、UL 关、神秘地图未知；UC 过洞表加入 205、207、210、212（第 4 节）。以后要定规则时可参考的规则事实（RMUC 2027 规则手册 V1.0.0，PDF 第 106、108 页）：己方基地增益点在七分钟阶段给激活的己方机器人 50% 防御、可兑换允许发弹量、解除虚弱；己方堡垒增益点只在己方前哨阵地不被己方控制时生效，给 50% 防御、射击热量冷却增益和“储备允许发弹量”；比赛 3 分钟后且己方控制对方前哨阵地时，可激活对方堡垒增益点，单次连续激活满 10 秒使对方基地护甲展开，激活者期间 100% 易伤。

除此之外，用户定义的地图图像、各区域多边形、六张表中的点/洞/起伏坐标、点性质、region 标签、home、巡逻顺序和前哨点清单都属于待填写数据，不由本文虚构（UC 过洞表的点和巡逻顺序已给出，见第 4 节）。
