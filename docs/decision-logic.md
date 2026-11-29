# BBT 完整设计方案

整理日期：2026-11-29。

本文是 BBT 设计总纲，其余设计文档均从属于本文。决策业务采用本文第 2 节；B 的职责、Action 语义、人工接管和执行顺序沿用指定的 27BT-UC B 执行器设计（BBT 适配版见 [navigation-executor.md](navigation-executor.md)），本文明确列出的地图/点表/起伏需求是新增差异。操作手输入仍由 A 按 `own_team` 转成己方 `decision` 坐标，B 不增加操作手坐标声明或第二次红蓝变换。B 的地图变换按所选地图配置开关启用。

相对于 UC 的 B 设计，本文加入用户明确提出的 BBT 要求：地图及点表可替换且每图巡逻名单显式配置、地图标定开关、无前哨地图开关、显式过洞和起伏开关、每张地图自有的洞与起伏数据，以及由地图输入决定的区域通行关系。UC B 设计中的其余职责、接口语义、导航流程、人工接管、行为树表达和等待规则照搬。没有在这些基线中定义的内容标为待定，不自行增加保护逻辑。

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

默认决策频率为 20 Hz。比赛进行时更新回家锁存，独立检查自主买弹、回血和复活，再按回家、己方前哨夺回、对方前哨争夺、巡逻的顺序产生移动候选。比赛状态采用 `game_progress=4`。业务优先级由行为树的条件、动作和控制节点表达。

### 2.1 自主移动优先级

| 优先级 | 条件 | 目标 |
| --- | --- | --- |
| 1 | 回家锁存成立 | 配置中的 home 点 |
| 2 | 己方前哨需要夺回，且存在 retake 点 | 配置顺序中的第一个可用 retake 点 |
| 3 | 对方前哨需要争夺，且存在 outpost 点 | 配置顺序中的第一个可用 outpost 点 |
| 4 | 前述候选均未选中 | 配置的巡逻环；无可用巡逻点时退选 home 点 |

回家锁存成立但没有可用 home 点时，不改选前哨或巡逻。巡逻没有可用点时选 home 是巡逻候选的退选，不建立回家补给锁存。点 ID 和点数属于地图配置，不是决策代码常量。

### 2.2 回家补给锁存

| 条件 | 默认规则 |
| --- | --- |
| 触发回家 | 血量比例低于 30%，或已知弹量少于 50 发 |
| 解除回家 | 血量比例至少 60%，且参与监控的弹量至少 150 发 |
| 弹量未知 | 不触发低弹回家，也不阻止血量恢复后的解除 |
| 不监控弹量 | `ammo_home_min < 0` 时仅按血量锁存和解除 |

血量和受监控弹量需同时恢复才解除。购买使资源恢复时照常更新锁存，不要求先到 home 点。

### 2.3 前哨任务

只有前哨血量和控制状态均已知时，才判断该侧状态。控制码 0 表示己方完全控制、1 表示己方临时控制、2 表示己方未控制。

- 己方前哨血量为 0，或阵地不由己方完全控制时，产生 retake 候选。
- 对方前哨不由己方完全控制时，产生 outpost 候选；对方前哨血量为 0 不单独表示任务完成。
- 己方 retake 优先于对方 outpost；未知状态不当作失守。
- 地图 profile 的 `enable_outpost=false` 时跳过己方 retake 与对方 outpost 两类前哨任务。资源条件不要求回家时，移动目标按该 profile 的巡逻名单选择。

关闭前哨任务开关不关闭独立的回家补给规则；因此“无前哨地图只巡逻”指无回家资源任务时只按巡逻名单移动。

### 2.4 巡逻和目标防抖

巡逻点 ID 顺序由所选点表显式给出。六张表彼此独立；空巡逻名单表示该组合没有巡逻目标，随后沿用无巡逻点时的回 home 规则。

巡逻名单按配置顺序循环。首次进入巡逻或当前点不在候选中时，取最近的可用点；无位置时取名单中的第一个。当前巡逻点已到达，或目标生效时间达到 15 秒时，选择下一个点；到达状态锁存，不因短暂离开清除。

普通自主目标首次建立时立即生效。后续目标需连续 3 帧一致，且当前目标已生效至少 2 秒或已到达，才替换当前目标。回家目标使用同一防抖；相同目标不重置生效时间。这里的帧数和时长是决策换点规则。

### 2.5 自主购买与复活

购买检查独立于移动目标选择，移动过程中仍可检查并提交购买请求。

| 类别 | 默认条件 | 请求 |
| --- | --- | --- |
| 买弹 | 已知弹量少于 30 发，金币至少 200 | 100 发 |
| 回血 | 存活、血量比例低于 40%、金币至少 300、裁判判定脱战 | 一次远程回血 |
| 免费复活 | HP 为 0 且裁判给出免费复活资格 | 免费复活 |
| 付费复活 | HP 为 0、无免费资格、裁判允许且余额达到裁判报价 | 付费复活 |

免费复活优先且不要求余额。付费复活不附加 200 金币门槛。默认各类策略尝试间隔为 10 秒。`auto_buy.enable=false` 关闭三类自主购买，`revive_enable=false` 单独关闭自主复活；买弹阈值为负或回血比例不大于 0 时关闭对应策略。人工购买直接作用于裁判系统，不由 BBT 重复发单。

上述复活触发条件属于 D 逻辑，但当前列出的 A `RefereeIntent.operation` 没有 REVIVE 操作。因此免费/付费复活的请求如何通过 A 或裁判桥发送尚无通信合同，不应映射成 REMOTE_HP 或其他现有操作。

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
| 比赛阶段、己方资源、前哨状态、购买/复活资格、脱战状态 | 决策所需裁判业务状态 | D 使用对应业务字段；B 只读比赛和人工任务生命周期所需字段 |

操作手坐标存在性由 A 在红蓝变换前按既有 `(0,0)` 协议判定；变换后的坐标即使为 `(0,0)` 也可有效。`own_team` 是 A/决策部署参数，不选择地图或点表。D 还订阅 B 发布的 `/sentry_pose`，它是本车位姿，不是 A 转发的队友位置，可用于巡逻候选的近点选择。除操作手目标外，保底 D 不需要 A 转发的队友或敌方坐标。

### 3.2 A 的裁判请求与桥接

A 通过 `/referee/intent` 接收 D 的单项请求。`operation` 为 REMOTE_AMMO、LOCAL_AMMO、REMOTE_HP 或 POSTURE；买弹数量只用于 LOCAL_AMMO，姿态类型/强化标志只用于 POSTURE。`request_id` 由 D 生成并用于关联 `/referee/result`；结果区分 SUCCEEDED/FAILED，并携带请求目标与裁判回读。A 按 operation 对应的请求槽/队列处理，不由 B 或 D 直接写桥接命令。SUCCEEDED 表示裁判回读达到请求的累计目标，不是命令已受理或 HP/弹量已到账；请求参数不可表达或发送后 1.1 秒未达到目标时返回 FAILED，不自动重试。窗口外迟到的裁判兑换仍可能发生，但已发布的 FAILED 结果不改为成功。

A 将裁判业务状态发布到 `/referee/state`。比赛阶段为 4 且已收到首份裁判状态后，A 按 30 Hz 发布 `/ref_tx`，包括没有活动请求时的当前累计目标；比赛外以 FAILED 收尾未完成请求、清空请求队列并停止 `/ref_tx`，但继续转发裁判状态。非比赛阶段的新业务请求被拒绝；新一局使用裁判的新局回读基准，request ID 继续递增。桥只把 `SentryCommand` 字段映射到电控/裁判通信字段，不计算费用、不增加购买次数，也不把串口发送成功视为裁判请求成功。A 的请求结果由裁判回读推进，不由 `/ref_tx` 的发布确认。

### 3.3 C 的自瞄意图转发

D 的长期 AimClient 对 `(target_type, target_id, fire, free_fire)` 去重；内容变化时由 D 的客户端分配新的 `request_id`，并发布完整 `AimCommand` 到 `/aim_executor/intent`。C 不分配或改写 ID，只缓存并通过 `/aim_executor/command` 转发当前消息。C 以 20 ms 周期重发相同命令和 ID；收到外部自瞄对同一 ID 的 `/aim_executor/receipt` 后停止重发，并向 D 发布一次相同 ID 的 `/aim_executor/result`。没有匹配回执时持续重发；回执只表示收到命令，不表示命中、完成瞄准或射击。目标检测、选择执行和射击由外部自瞄负责。

BBT 当前规则只明确 A 的采购/姿态触发条件，没有定义 D 如何为 C 选择 `target_type/target_id`、何时开火或使用自由选敌；这些字段及话题合同已列出，决策生成规则仍是待确认项，不能从保底导航或敌方位置字段推断。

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
      tunnel_center_samples:
        - tunnel_id: <tunnel_id_1>
          official_map_center_xy: [x, y]
          field_map_center_xy: [x, y]
        - tunnel_id: <tunnel_id_2>
          official_map_center_xy: [x, y]
          field_map_center_xy: [x, y]
        # 共 2 到 6 条；同一 tunnel_id 绑定官方图/实地 map 的同一洞中心
    enable_outpost: true
    enable_rough_terrain: <true|false>
    regions: <由用户确定的 UC region 多边形>
    point_tables:
      enable_tunnel_true:
        points: <UC 过洞完整点表>
        tunnels: <每洞含 id、center_point_id、alignment_point_ids>
        rough_crossings: <起伏侧点引用>
        direct_region_pairs: <本表可直接导航的 region 对>
        selectors: <本表 home、patrol、retake、outpost 点 ID>
      enable_tunnel_false:
        points: <UC 不过洞完整点表>
        tunnels: []
        rough_crossings: <本表起伏侧点引用>
        direct_region_pairs: <本表可直接导航的 region 对>
        selectors: <本表 home、patrol、retake、outpost 点 ID>
  UL:
    images:
      official: <UL official map image>
      field_map: <UL field-built map image>
      mystery: null
    calibration:
      enable_red_blue_calibration: true
      enable_official_to_map_calibration: true
      tunnel_center_samples: <2 到 6 条 tunnel_id + 官方图中心坐标 + 实地 map 中心坐标>
    enable_outpost: false
    enable_rough_terrain: <true|false>
    regions: <由用户确定的 UL region 多边形>
    point_tables:
      enable_tunnel_true:
        points: <UL 过洞完整点表>
        tunnels: <每洞含 id、center_point_id、alignment_point_ids>
        rough_crossings: <起伏侧点引用>
        direct_region_pairs: <本表可直接导航的 region 对>
        selectors:
          home: <一个 home 点 ID>
          patrol: [<巡逻点 ID，按巡逻顺序>]
          retake: []
          outpost: []
      enable_tunnel_false:
        points: <UL 不过洞完整点表>
        tunnels: []
        rough_crossings: <本表起伏侧点引用>
        direct_region_pairs: <本表可直接导航的 region 对>
        selectors:
          home: <一个 home 点 ID>
          patrol: [<巡逻点 ID，按巡逻顺序>]
          retake: []
          outpost: []
  unofficial_mystery:
    images:
      official: null
      field_map: null
      mystery: <unofficial mystery map image with point IDs/properties marked>
    calibration:
      enable_red_blue_calibration: false
      enable_official_to_map_calibration: false
    enable_outpost: false
    enable_rough_terrain: <true|false>
    regions: <由用户在神秘地图上确定的 region 多边形>
    point_tables:
      enable_tunnel_true:
        points: <神秘地图过洞完整点表>
        tunnels: <每洞含 id、center_point_id、alignment_point_ids>
        rough_crossings: <起伏侧点引用>
        direct_region_pairs: <本表可直接导航的 region 对>
        selectors:
          home: <一个 home 点 ID>
          patrol: [<巡逻点 ID，按巡逻顺序>]
          retake: []
          outpost: []
      enable_tunnel_false:
        points: <神秘地图不过洞完整点表>
        tunnels: []
        rough_crossings: <本表起伏侧点引用>
        direct_region_pairs: <本表可直接导航的 region 对>
        selectors:
          home: <一个 home 点 ID>
          patrol: [<巡逻点 ID，按巡逻顺序>]
          retake: []
          outpost: []
```

`tunnel_center_samples` 是地图级标定输入，与六张点表独立。一条记录不可拆开：同一个 `tunnel_id` 同时关联官方图与实地 field map 上同一个洞中心。UC 与 UL 各提供 2 到 6 条记录；这同一批记录拟作为红蓝标定与官方图到 map 标定的共同输入，如何用它们计算各变换尚待确认。标定不读取点表洞中心坐标，点表选择也不读取标定结果。神秘地图关闭两种标定。

### 4.1 需要人工提供的地图与构型输入

运行时显式传入 `map_type` 与 `enable_tunnel`，两者均无默认值。`map_type` 取 `UC`、`UL`、`unofficial_mystery`；`enable_tunnel=true` 选择该地图的过洞表，`false` 选择不过洞表。两项共同选择六张表之一。`own_team: red|blue` 是 A/决策使用的阵营参数，不选择地图或点表。两个标定开关属于地图 profile，不是额外运行时选择参数；本方案固定 UC/UL 为开启、神秘地图为关闭。每个 profile 的 `enable_outpost` 和 `enable_rough_terrain` 也属于地图配置。

`map_type` 与 `enable_tunnel` 必须以相同值提供给 D 和 B：D 从所选表读取 home、patrol、retake、outpost 选择器；B 从同一表读取点坐标、region 标签、洞/起伏记录和直接跨区关系。`own_team` 单独提供给 A/决策，不进入 `maps.yaml`。这两个地图选择值在一场运行中固定；地图切换通过下一次启动时显式选择完成，在线热切换的过程未定义。

地图参考图应为覆盖完整场地的俯视图或场地图/CAD，能辨认区域边界、洞、起伏通道和战略点。图上标明坐标原点与 x/y 正方向；有透视的现场照片应另配俯视图或校正图。图像供人工确认几何和标点，不代替数值坐标：点坐标、多边形顶点和标定数据仍须以米填写。若只能给像素坐标，另提供图上已知长度以换算为米。

图上最好标出 region 边界和名称、home 点、巡逻点、前哨点、每个洞的中心与两侧点、每条起伏通道的两侧点。图面标注可带点 ID，方便逐项对应点表；这些 ID/坐标仍以点表为准。

| 输入 | 由用户填写的内容 | 所属配置 |
| --- | --- | --- |
| 地图类型 | `map_type: UC|UL|unofficial_mystery` | 运行参数 |
| 是否过洞 | `enable_tunnel: true|false` | 运行参数 |
| 阵营 | `own_team: red|blue`；A 按此值转换操作手场地坐标 | 部署选择 |
| 地图参考图 | 完整场地俯视图；在图上标出坐标原点和 x/y 正方向 | map profile |
| 坐标框架 | x/y 单位为米、原点在图上的位置、x/y 正方向 | map profile |
| 区域 | 每个 region 的名称和一个或多个多边形；重叠时用较高 `priority` 覆盖较低者 | map profile |
| 点表 | 六张完整且独立的表；每个点填写 `id`、`property`、`xy`，区域点/通道侧点填写 `region`，洞中心不填 `region` | `map_type` + `enable_tunnel` |
| 战略点用途 | 每张点表各自填写 home、巡逻及适用的 retake/outpost ID 和巡逻顺序 | 所选点表 |
| 红蓝标定 | `enable_red_blue_calibration`；UC/UL 开启，神秘非官方地图关闭 | map profile |
| 官方图到 map 标定 | `enable_official_to_map_calibration`；UC/UL 开启，神秘非官方地图关闭 | map profile |
| 标定样本 | UC/UL 各提供 2 到 6 条记录；每条是同一洞的 `tunnel_id`、官方图中心坐标和实地 map 中心坐标 | map profile，独立于点表 |
| 洞与起伏点 | 各自点表按该哨兵构型填写需要的通道点；洞中心不填 region，两侧点人工填写 region | 点表 |
| 起伏开关 | `enable_rough_terrain`；关闭时该地图所选点表中的起伏边不参与路由 | map profile |
| 直接跨区 | 每张点表中不触发洞/起伏流程而直接普通导航的 region 对；适用时将同侧 low↔high 明确列入 | 所选点表 |

配置规则不替用户决定某个点属于哪个 region、哪个点是 home、巡逻点有哪些、哪些洞/起伏存在或哪些区域可直接导航；这些全部来自上表的人工输入。UC/UL profile 固定启用两类标定，神秘地图固定关闭两类标定；UC 启用前哨，UL 与神秘地图关闭前哨。

`priority` 是区域多边形重叠时的覆盖优先级，不是点表顺序或导航路线顺序。只有位置同时落在多个 region 多边形内时才使用它；priority 数字较高的 region 获胜。发生重叠的 region 必须有不同 priority。多边形不重叠时 priority 不影响分类。例如，大区域可设为 priority 1，覆盖在其上的小区域可设为 priority 2。

地图图像和各类数值坐标都需要明确以米为单位的原点与轴向。地图总宽、高不是必填输入；只有在用户提供像素坐标而不是米制坐标时，才需额外给出图像比例或已知长度。UC/UL 点表坐标的源坐标框架和变换次序仍需确认，见第 15 节。

统一地图数据包包含：

- 五张图像：UC 官方图、UC 实地 map、UL 官方图、UL 实地 map、神秘非官方地图图像。神秘地图图像标出点表中的点 ID/性质；该图区域多边形由你确定并填写。
- UC、UL 与神秘非官方地图各自的坐标框架、区域名称和多边形；直接跨区关系属于各自的六张点表。
- UC/UL 地图级标定开关和 tunnel center 样本。神秘非官方地图两种标定均关闭。
- 六张完整点表：UC 过洞、UC 不过洞、UL 过洞、UL 不过洞、神秘地图过洞、神秘地图不过洞。每张表包含其全部点和通道数据，不从其他表继承点。
- 每个点具有 `id`、`property`、`xy`；`id` 是 D→B Action 所用的整数点 ID，在单张表内唯一；六张互斥表之间可复用编号。普通区域点与洞/起伏两侧点另有用户填写的 `region`。洞中心是纯几何点，只需 ID、property 与坐标，不填 region。
- 每张点表自身包含 home、巡逻及适用的 retake/outpost ID 列表、巡逻顺序、洞和起伏定义及直接跨区关系列表。洞定义把 tunnel ID、中心点 ID、两侧对正点 ID 放在同一记录中；起伏定义引用本表的两侧点 ID。
- `enable_outpost=true` 仅用于 UC，UC 过洞与不过洞两张表都提供前哨点；UL 与神秘地图设置为 false，其四张点表没有前哨点。
- `enable_rough_terrain` 属于地图 profile；`direct_region_pairs` 属于所选点表，六张表分别维护。

区域数据示例：

```yaml
regions:
  - name: <user_region_name>
    priority: <integer priority used only on polygon overlap>
    polygons:
      - [[x1, y1], [x2, y2], [x3, y3], ...]
```

点表字段示例（位于所选地图的单张 point table 中）：

```yaml

points:
  - id: <unique_int32_point_id>
    property: <user_assigned_property>
    xy: [x, y]
    region: <user_assigned_region>
  - id: <tunnel_center_point_id>
    property: tunnel_center
    xy: [x, y]
    # tunnel center has no region

tunnels:
  - id: <tunnel_id>
    center_point_id: <tunnel_center_point_id>
    alignment_point_ids: [<side_point_a>, <side_point_b>]

rough_crossings:
  - id: <rough_crossing_id>
    alignment_point_ids: [<side_point_a>, <side_point_b>]

direct_region_pairs:
  - [<region_a>, <region_b>]

selectors:
  home: <home_point_id>
  patrol: [<patrol_point_id_1>, <patrol_point_id_2>]
  retake: []
  outpost: []
```

`property` 是每个点的性质/用途，由用户逐点填写。每张表的所有点、洞记录和起伏记录位于同一个点表配置项中；洞 ID、中心点 ID 和两侧点 ID 同属一条洞记录。点本身只在 `points` 中定义一次，洞/起伏记录通过 ID 引用，不复制坐标。标定样本位于地图级 `calibration`，不属于任何点表。

地图图像/点位坐标框架：五张图像均随 `maps.yaml` 配套提供，UC/UL 各包括官方图和实地 map 图，神秘地图图像标注点 ID/性质；所有点坐标与 region 多边形顶点均以米记录。UC/UL 点表坐标应使用官方图坐标还是校准后的 decision 坐标，当前尚未规定；该选择决定 B 如何组合红蓝标定与官方图到 map 标定，需先确认后才能冻结点表坐标契约。神秘地图不应用这两项标定，其点表坐标按神秘地图图像采用的坐标框架记录。

`UC` 与 `UL` 必须分别提供 2 到 6 条 `tunnel_center_samples`。每条包含一个 tunnel ID、该洞中心在官方图中的坐标，以及同 ID 洞中心在实地 map 中的坐标。洞 ID 与中心坐标作为一条标定样本整体使用；同一批样本拟作为红蓝标定和官方图到 map 标定的共同输入，变换公式与拟合方式待确认。神秘非官方地图关闭两项标定，不提供标定样本。样本与过洞/不过洞点表相互独立；它们不能用来生成、筛选或补全任一张点表。

如果地图没有前哨任务，`enable_outpost` 显式为 false，retake/outpost ID 列表显式为空；这类地图按血弹回家规则和人工指定的巡逻名单选择移动点。

目前已明确三类地图：`UC`、`UL` 和神秘非官方地图；每类有过洞/不过洞两张点表。输入 `map_type` 和 `enable_tunnel` 即唯一选择一张表。标定开关和 tunnel center 样本只随地图类型选择，不随 `enable_tunnel` 变化，也不依赖所选点表。五张图像、区域和六张点表同处 `maps.yaml`。

| `map_type` | `enable_tunnel` | 选用点表 | 两项标定 | 前哨 |
| --- | --- | --- | --- | --- |
| `UC` | `true` | UC 过洞 | 开启 | 有 |
| `UC` | `false` | UC 不过洞 | 开启 | 有 |
| `UL` | `true` | UL 过洞 | 开启 | 无 |
| `UL` | `false` | UL 不过洞 | 开启 | 无 |
| `unofficial_mystery` | `true` | 神秘地图过洞 | 关闭 | 无 |
| `unofficial_mystery` | `false` | 神秘地图不过洞 | 关闭 | 无 |

每张点表的洞表使用该地图/构型自己的洞数，可以与其他表不同；不过洞表显式填写 `tunnels: []`。一个洞记录把 tunnel ID、中心点 ID 和两个侧对正点 ID 放在一起。两侧点提供坐标和人工填写的 region，中心点提供洞内连续通过位置；中心点不属于 region。三个坐标共同确定洞的位置与轴线。两侧点不带固定行进方向：从哪一侧 region 出发，就用哪侧点作入口、另一侧点作出口；反向时交换入口和出口，中心点不变。点表不固定洞数或洞名，路由不写死洞坐标。

起伏通道不固定使用任何 region 名称或固定区域配对。地图显式声明 `enable_rough_terrain`；无起伏时关闭并显式填写 `rough_crossings: []`。有起伏时，每条通道只输入两个侧点 ID。B 从两个点的人工 region 得到连接关系；本次路线从哪侧出发，就用该侧点作入口、另一点作出口，反向时交换。点数、区域名称、位置和通道数量都由 profile/点表数据决定，不写入起伏执行算法。起伏执行器依次导航到这两个点，不折叠、不展开。

通行关系由当前选中的完整点表提供：同 region 直接导航；该表 `direct_region_pairs` 中的 region 对直接导航；洞边和起伏边分别由该表的洞记录和起伏通道记录给出。对实际存在同侧 low↔high 直达关系的地图/构型，必须将对应区域对列入该表。其余跨 region 组合没有通行边，不执行。六张表分别定义关系，不从另一表继承。

B 从所选点表的 region 与通行数据构造图。`enable_tunnel=false` 时选择不过洞表且不建立洞边；`enable_tunnel=true` 时选择过洞表并使用该表的洞边。`enable_rough_terrain=false` 时不建立起伏边；开启时才可使用所选点表声明的起伏边。同 region 和 `direct_region_pairs` 是普通导航边。仅有洞边的路线沿用 UC B 规则：优先最少洞数；在当前可行的最少洞数洞中，按本车当前位置到洞中心的距离选择最近者；每次到洞出口后重新按当时位置选择下一洞。只存在一条起伏边路线时，按配置的两侧点确定方向并通过；包含多条起伏边、或洞与起伏边可组合出多条路线时的路线代价/优先规则尚未定义，见第 15 节。若当前表和开关没有可达路线，不执行该跨 region 请求。更换 profile/点表后不沿用旧表连接关系。

地图中的点表坐标与区域多边形都以米记录。UC/UL 的 profile 打开红蓝标定和官方图到实地 map 标定，并提供地图级 tunnel center 样本；样本分别如何拟合/定义两项变换尚待确认。神秘非官方地图不应用这两项标定。以上开关由 `map_type` 选出的 profile 决定，不由 `enable_tunnel` 决定。具体点表源坐标框架、变换公式及顺序尚待确认。操作手点沿用 A 转换到己方 decision 坐标后交给 B 的既有处理。

区域分类读取 `regions` 中的 priority 与多边形：若位置同时落入多个 region，选 priority 较高者；每个 region 可有多个多边形。region 名称和多边形由各 profile 提供。区域多边形用于分类本车位姿和操作手坐标；点表中普通点及通道侧点的 region 仍由用户手工填写，多边形分类不自动改写点表标签。洞中心不判 region。穿越期间区域保持为起点 region；到达另一侧对正点后更新为终点 region。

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
| C ↔ 外部自瞄 | 当前 `AimCommand` 与 `AimReceipt` | 按 `request_id` 匹配；receipt 只确认收到 |

`RefereeState` 的地图/位置字段中，D 不读取、不依赖队友位置 `heavy_x/y`、`standard_3_x/y`、`standard_4_x/y`，也不读取、不依赖敌方位置 `enemy_x/y[4]`。D 需要比赛阶段、己方 HP/弹量/资源、前哨状态和购买/复活资格等裁判业务状态；A 的宽消息即使包含位置，保底 D 仍不使用它们。B 读取 `referee_alive`、`game_progress`、`out_of_combat` 和操作手目标字段。B 与 D 均不需要队友/敌方位置来完成保底导航决策。

#### `/referee/state` 的消费范围

| 消费者 | 使用的数据 | 忽略的数据 |
| --- | --- | --- |
| D | 比赛阶段、己方 HP/弹量/资源、前哨状态、购买/复活资格等决策所需裁判业务状态 | 队友和敌方坐标，包括 `heavy_x/y`、`standard_3_x/y`、`standard_4_x/y`、`enemy_x/y[4]`；操作手坐标不作为自主点 ID |
| B | `referee_alive`、`game_progress`、`out_of_combat`、操作手目标存在标志与坐标 | 队友和敌方坐标 |

## 6. 区域路由与过洞开关

`enable_tunnel` 是必填运行参数。它与 `map_type` 一起选择六张完整点表之一；每张表分别维护点、洞/起伏通道、战略点清单和直接跨区关系。地图 profile 的 `enable_rough_terrain` 再决定所选表中的起伏边是否参与路由。

### 6.1 过洞开启

`enable_tunnel=true` 时，B 只读取该地图过洞表中的洞边；`enable_tunnel=false` 时只读取不过洞表且不建立洞边。仅有洞边参与候选的路线按 UC B 规则优先最少洞数；在能推进到当前段目标的最少洞数候选中，选择本车当前位置到下一洞中心距离最近的洞。每个洞完成后重新用当前位置选择下一洞。没有可行洞路线时不改走未配置的跨区域导航。所选表中的起伏边只有 `enable_rough_terrain=true` 时才参与路由；其与直接边或洞边重叠，以及同时存在多条起伏/洞起伏混合路线时的优先规则列入第 15 节。

每个洞完成后更新到出口对正点的 region，再根据当前位姿和最终目标在当前所选点表上重选剩余路线。洞的位置与几何轴线由两侧对正点和中心点坐标决定；连接 region 由两侧点的人工标签决定。本次行进方向由出发 region 决定，不由点表顺序决定。区域间可能经过哪些中间 region 不在算法中写死；改变 `map_type` 或 `enable_tunnel` 后，路由使用新选择的完整点表。

### 6.2 过洞关闭

`enable_tunnel=false` 时加载不过洞点表，不进入洞路由、不选择洞、不提交洞用 `NavigateThroughPoses`、不发折叠或展开命令。仅当地图 `enable_rough_terrain=true` 时，该表中的起伏边才按起伏执行器通行；关闭时起伏边不参与路由。同 region 和当前表的 `direct_region_pairs` 按普通导航处理。没有配置可用通行关系的跨 region 请求不执行。

| 当前点表 | 可用通行关系 |
| --- | --- |
| 同 region | 普通导航 |
| 当前点表 `direct_region_pairs` 中的 region 对 | 普通导航，不触发洞或起伏流程 |
| `enable_tunnel=true` 且过洞点表含该洞连接 | 按洞执行器通行 |
| 当前表含起伏连接且地图 `enable_rough_terrain=true` | 按起伏执行器通行 |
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

当 `enable_rough_terrain=true` 且路由选中一条起伏边时触发。B 根据起点 region 从该通道的两个对正点中选择入口和出口：

1. 以 `NavigateToPose` 到入侧起伏对正点。
2. 入口段成功后，持续请求 FOLLOW（模式 3），直到 `/chassis_mode` 回报 FOLLOW。
3. 以 `NavigateToPose` 到出侧起伏对正点。
4. 出侧段成功后，持续请求 ROTOR（模式 2），直到 `/chassis_mode` 回报 ROTOR。
5. 更新到出侧 region，继续到原始目标。

该流程是与过洞执行器并列的 B 子树/执行分支。两侧对正点按各自人工 region 绑定，点表顺序不定义通行方向；反向通行时交换入口和出口。流程使用 FOLLOW 通过起伏，结束后恢复 ROTOR；不折叠、不展开，不调用洞用 `NavigateThroughPoses`，不因地图区域名称、坐标轴方向或通道位置改变而改动执行代码。

起伏执行器与过洞执行器一样由行为树节点分步推进；运行进度存在 B 的跨帧执行数据中，不另建业务阶段状态机。

## 8. 操作手坐标接管

操作手输入是坐标，不是点表 ID。B 从 A 的 `/referee/state` 读取 `referee_alive`、`has_operator_target` 和 `operator_target_x/y`；A 在官方坐标中先判断原始 `(0,0)` 无目标，再按 `own_team` 转成己方 decision 坐标。B 不做红蓝变换，只按地图坐标处理将目标变为 Nav2 map 目标。操作手坐标与本车转换位姿共用区域分类过程。

A 按原始 `map_target_x/y` 是否为 `(0,0)` 产生 `has_operator_target`，再将有效坐标按 `own_team` 转成己方 decision 坐标。B 收到 `has_operator_target=false` 时不建立人工任务；收到目标时仅在 `referee_alive == 1` 且坐标不同于上次记录时建立/替换任务。相同坐标是裁判重发，不建立新任务。上次坐标和当前任务分开保存；释放任务不清除上次坐标。B 不从变换后坐标推导有效性。比赛不进行时，B 清除人工任务和坐标去重记录。

人工任务优先于 D 的自主目标；人工任务期间只保留最新的决策目标。若 D 替换其 Action Goal，旧 Goal 取消，新 Goal 保持 RUNNING 并暂存。新人工坐标替换当前人工任务。人工任务没有固定过期时间；只有不同的新坐标替换它，或最终人工目标到达后连续脱战满 10 秒才交还给最新决策目标。到达人工点不向 D 报告决策成功。

接收新坐标时：

- 洞外：替换当前目标，并取消 B 自己的旧导航 goal。
- 已提交洞穿越：保存最新坐标，先完成本洞到出侧、展开、ROTOR 确认，再执行新坐标。
- 已提交起伏通行：按同一“完成当前通行后处理新任务”的方式，先到出侧起伏对正点并恢复 ROTOR，再处理最新目标；不折叠。

到达最终人工目标后，根据裁判 `out_of_combat` 连续累计 10 秒；期间再次交战则清零。没有 60 秒或其他操作手任务超时。新坐标到来时清除原到达/脱战计时。

操作手坐标与自主目标共用同一套通行开关和路由表：根据所选地图、`enable_tunnel` 选出的点表及该地图的起伏开关进行路由。人工目标不吸附到点表 ID。

## 9. 业务 Action 和等待语义

B 的一次导航 Action 只有成功与取消两种终态：

- D 的最终目标点到达后，Action SUCCEEDED。
- D 替换目标、主动撤销或比赛结束时，Action CANCELED。
- 人工占用、普通导航、洞流程、起伏流程以及模式/机构反馈等待期间，Action 保持 RUNNING。
- 非法目标 ID 在 Action 接收阶段 REJECT；这不产生已接受 Goal 的 FAILED 终态。
- 不增加 FAILED 业务终态、失败原因字段、超时、重试次数、冷却时间、备用路线或自动停止行为。

过洞期间 phase 为 2，D 沿 UC B 设计在该 phase 抑制开火意图。起伏流程使用普通 `NavigateToPose`，保持 phase 1；本方案不扩展 UC 的 phase 编码。

D 替换导航目标时，旧 B Action Goal 进入 CANCELED，新 Goal 成为 B 当前请求。人工占用或已提交洞/起伏通行期间，新 Goal 可保持 RUNNING 并由 B 暂存；物理通行完成后 B 执行最新目标。B 取消普通 Nav2 导航时仅取消自己的 goal handle。已经提交的洞用 `NavigateThroughPoses` 是否在 D 显式取消时继续到出口，UC 设计对“改目标/新人工坐标”有明确等待规则，但未单独定义显式 cancel 的完成顺序，列入第 15 节。

没有可用通行关系时，B 不发送 Nav2 目标且不报告成功，当前业务 Action 保持 RUNNING。此状态的 phase 显示值未定义。Nav2 对普通导航或穿洞返回 ABORTED、外部取消等非成功结果后的行为也未定义；本方案不补自动重试、超时或 FAILED 终态。

## 10. B 的行为树和运行状态

B 持有独立树。控制流程沿用 UC 的 ReactiveSequence、ReactiveFallback、Sequence 和 ForceFailure：树负责表达比赛门控、人工优先级、路由选择和执行顺序；跨 tick 导航、通行与反馈等待使用 StatefulActionNode。

```text
ReactiveSequence(BRoot)
├─ ReadInputs
└─ ReactiveFallback(MatchOrStandby)
   ├─ ReactiveSequence(InMatch)
   │  ├─ MatchRunning
   │  ├─ ObserveOperator
   │  ├─ ReactiveFallback(OperatorOrDecisionTarget)
   │  │  ├─ Sequence(OperatorTask)
   │  │  │  ├─ HasOperatorTask
   │  │  │  └─ ReactiveFallback(ReleaseOrKeep)
   │  │  │     ├─ ForceFailure(Sequence): OperatorClear10s → ConsumeOperator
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
| `SyncActionNode` | `ReadInputs`、`ObserveOperator`、`PrepareTunnel/Rough`、`CompleteTunnel/Rough`、`ConsumeOperator`、`Select*Target` | 更新一次性输入/运行事实或选定本段任务 |
| `StatefulActionNode` | `NavigateToPose`、`NavigateThroughPoses`、`SetFollow`、`SetRotor`、`RequestFold`、`RequestUnfold` | 跨 tick 等待 Nav2 Action 结果或电控反馈 |
| `Condition` | `MatchRunning`、`HasOperatorTask`、`OperatorClear10s`、`NeedsTunnel/Rough`、`Folded`、`Unfolded` | 判定并选择树分支 |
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
| 点表选择 | UC 当前几何配置 | `map_type` 与 `enable_tunnel` 两个参数选择 UC/UL/神秘地图的过洞/不过洞六张独立点表 |
| 无前哨地图 | 该版没有本方案的 profile 开关 | `enable_outpost` 关闭时不选 retake/outpost，资源优先级之后按该图巡逻规则运行 |
| 场地坐标 | 示例采用固定 28×15 | 每图自定米制坐标原点和轴向；总宽高不作为必填输入 |
| 地图标定 | 使用 UC B 的标定变换 | UC/UL 使用地图级 tunnel ID 与同洞中心坐标样本，神秘地图关闭两类标定；样本独立于点表 |
| 过洞 | 跨区按 tunnel graph，最少洞数优先；同为最少洞数时按当前位置到洞中心距离选择下一洞 | `enable_tunnel` 直接选择该地图的过洞或不过洞完整点表 |
| 洞与点表 | 该版列出当前洞配置 | 六张完整点表同放一份地图数据中；各表含点 id/property/xy/region 及洞/起伏定义 |
| 起伏通行 | 本方案新增 | 每图显式声明起伏开关和通道；每条只提供两个带人工 region 的侧点，执行时切 FOLLOW 通过并恢复 ROTOR，不折叠 |
| 区域连接 | UC 使用当前图的 region 和洞关系 | region 多边形由地图 profile 提供；洞边、起伏边和直接通行关系由所选点表提供，不写入 UC 当前图的区域名或拓扑 |
| 操作手坐标 | UC 后续草案由 A 转成 decision 坐标 | B 延续该行为，不增加坐标声明或二次红蓝变换 |
| A 的宽字段 | A 向 D 发布宽裁判状态 | 保留 UC 的宽字段接口；D 可接收宽消息但不读取或依赖队友/敌方位置，B 接收操作手目标，D 从 B 接收本车转换位姿 |

此处的“不执行”表示不向 Nav2 提交目标、不把该请求误当成功；Action 按 UC 既有成功/取消合同保持 RUNNING，直到被取消或替换。

## 13. 不纳入本方案的附加设施

方案严格止于上述业务和执行流程，不增加定位质量评分、定位等待/过期门槛、传感器数据时效门槛、导航失败超时、自动重试、冷却、备用路线、自动停车或速度覆盖、折叠超时、地图切换自动恢复、仿真/实车安全守卫等设施。

## 14. 方案验收场景

以下是该设计要求的行为核对，不表示已实现或已通过测试：

- 提供 `map_type` 和 `enable_tunnel` 后，选择结果严格按第 4 节六行映射；不读取其他地图或构型选择参数。
- D 与 B 收到相同的 `map_type`、`enable_tunnel`，分别从同一张表读取战略点选择器和几何；切换地图后巡逻环显式变成新表的巡逻顺序。
- UC/UL 各提供同一组 2 到 6 条洞 ID 与中心坐标样本，拟作为两种地图级标定的共同输入；切换 `enable_tunnel` 不改变样本。标定公式和拟合验收规则确认后再核对结果。神秘地图不执行两类标定。
- `enable_tunnel=true` 时，读取该地图的过洞点表，洞入口、中心和出口来自该表，按设计中的 FOLLOW、折叠、中心/出口、展开、ROTOR 顺序执行。
- `enable_tunnel=false` 时，选择不过洞点表，不运行洞树、不发送洞多位姿 Action、不发折叠/展开命令。
- 地图无起伏时 `enable_rough_terrain=false` 且通道表为空；有起伏时开关打开后按配置的两个带人工 region 的对正点双向通行，执行期间为 FOLLOW，结束后恢复 ROTOR，不折叠。
- `enable_tunnel=false` 时使用所选地图的不过洞点表；该表若配置起伏边则按起伏流程执行，`direct_region_pairs` 中的跨 region 只作普通导航，不触发地形子树。
- `enable_rough_terrain=false` 时即使所选表中存在起伏记录，也不选取或执行该起伏边；同侧 low↔high 仅在对应表的 `direct_region_pairs` 中声明后才普通导航。
- 关闭洞时，通行表外的跨区域目标没有 Nav2 请求，且不报告到达成功。
- 决策 `route_point_ids` 按顺序逐个作为普通目标执行，随后执行最终点。
- 人工坐标优先于自主目标；洞或起伏通行已开始后，新任务在当前通行到出侧后处理。
- B 取消只针对自己持有的 Nav2 goal；目标到达与通行反馈按 UC 的 Action/phase 语义返回。
- 行为树和执行事实由独立 B 持有；D 重建不丢失 B 当前任务。
- `/referee/intent` 与 `/referee/result` 按 request ID 对应；`/aim_executor/intent` 至外部自瞄匹配 receipt 后只报告接收，不报告命中。
- `/referee/state` 可携带队友/敌方坐标，但 D 不消费它们；B 只消费操作手坐标与裁判生命/阶段/脱战字段。

## 15. 未定义项

以下内容是目前不能从用户已给要求或指定的 27BT-UC B 设计唯一推出的设计决定；在确认前不伪装成已定逻辑，也不加自动保护行为：

1. **坐标与标定公式**：UC/UL 每条样本目前描述为同一 `tunnel_id` 在官方图和实地 map 图上的洞中心坐标。需要确认 2–6 对样本如何同时定义红蓝标定和官方图到 Nav2 `map` 的变换、各自的公式/坐标系/执行节点及组合顺序；还需确认 UC/UL 点表与 region 多边形究竟以官方坐标、己方 `decision` 坐标还是 field-map 坐标记录。没有这些定义，不能唯一写出点 ID 和 `/odom` 之间的正逆变换。关闭标定的神秘地图，其点表坐标与 Nav2 `map` 是否直接重合也需明确。还需明确地图级红蓝标定开关由哪个节点读取，避免与 A 已完成的操作手红蓝转换重复应用。
2. **路由代价及边重合**：只含洞边时沿用 UC 的最少洞数、下一洞中心最近规则；只含唯一一条起伏边时按两侧点通过。若有多条起伏候选、洞和起伏可以组成不同路线，或同一 region pair 同时列为直达/洞/起伏边，优先级和路线代价待确认。
3. **操作手释放边界**：不同坐标替换任务、到点后连续脱战 10 秒释放、比赛外清除任务与去重历史已定。`has_operator_target=false` 不建立新任务，也不清除现有任务；`referee_alive=0` 阻止建立新任务，但不会单独中断现有任务。
4. **取消正在进行的通行**：目标替换或新人工坐标在已提交洞/起伏通行期间按既定语义暂存新任务，当前通行到出口后再执行。D 显式取消当前 Action 时，已提交 Nav2 洞穿越是否继续到出口以及 Action 何时进入 CANCELED，UC 文档没有分别规定。
5. **Nav2 非成功结果**：普通 `NavigateToPose` 或洞 `NavigateThroughPoses` 返回 ABORTED/外部 CANCELED 的处理未定义。B 的业务 Action 没有 FAILED 终态；本文不自定重试、超时、冷却或恢复行为。
6. **不可达目标的 phase**：不支持的 region pair 不提交 Nav2 目标，Action 保持 RUNNING；这种等待状态显示 phase 0、1 或其他值尚未定义。
7. **途经点生产**：B 的 `route_point_ids` 接口及逐个普通导航语义已定；本文的 BBT 决策只产生最终战略点 ID，故当前发送空数组。若未来 D 需生成途经点，生成规则及它们能否跨 region 待另行确定。
8. **C 的决策规则**：ROS 消息、接收回执及重发规则已定；BBT D 何时设置何种 `target_type/target_id`、`fire`、`free_fire` 尚未在当前保底决策逻辑中定义。不得根据 RefereeState 中的敌方位置字段自行推导。
9. **地图在线切换**：本方案按启动参数选择地图和构型；运行中动态改 `map_type`/`enable_tunnel` 的行为未定义。
10. **RefereeState 扩展字段类型**：本设计要求 A→D/B 的 `RefereeState` 携带 `has_operator_target`、`operator_target_x/y`；字段名和语义已定，但要冻结消息前还需明确其 ROS primitive 类型及版本兼容方式。
11. **复活请求接口**：D 的免费/付费复活条件已写入第 2.5 节，但 A 的四种 `RefereeIntent.operation` 没有 REVIVE，也没有其他已定复活命令路径；复活的载荷、话题/桥接映射和回读结果合同待确认。

除此之外，用户定义的地图图像、各区域多边形、六张表中的点/洞/起伏坐标、点性质、region 标签、home、巡逻顺序以及 UC 前哨点清单都属于待填写数据，不由本文虚构。
