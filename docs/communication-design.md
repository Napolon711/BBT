# 电控线协议与 A 裁判执行器（BBT 适配版）

> **外部仓库 `Jiu-xiao/rmsim` 使用边界（所有者 2026-11-29 定，2026-11-30 更新）**：上游仓库 `Jiu-xiao/rmsim` **本身只读**——严禁对它做任何改写、删改或提交，严禁向它推送任何内容。本机 clone 可拉取、使用、修改；**rmsim 的代码如果能改善我们的仿真，可以进入我们的仓库**（所有者 2026-11-30 原话，取代 2026-11-29 的"衍生成果不进任何仓库"）。唯一的红线：**仿真相关内容（含 rmsim 衍生内容）不得上传 GitHub——不上传就不算外传**；在所有者明确指示之前，不向任何 GitHub 仓库推送仿真内容，其代码、场地、资产也不发布到 GitHub 或其他公开位置。本文档中涉及 rmsim 的任何需求、设计或验证步骤均受此边界约束。

整理日期：2026-11-29。本文由 27BT-UC《通信约定》（2026-11-29 版）按 BBT 设计要求改编，从属于 [decision-logic.md](decision-logic.md)：裁判业务字段的消费方式以该文第 2、3 节为准，D 的决策业务不来自本文。本文保留两类基线内容：电控/桥之间的 LibXR 线协议，以及 A 裁判执行器的请求、发送与结果判定规则。本文是设计要求，不表示 BBT 已按此实现。

电控提供已解析的具名业务数值；桥只做 LibXR 与 ROS 2 格式转换。上位机不接收、不解析裁判系统原始帧，不从裁判帧位宽推导购买限制。LibXR 自己的封包、校验和串口传输属于桥的传输职责。电控与裁判系统之间如何解析、发送，由电控实现。

本文的字段、大小及偏移是本项目 LibXR 业务载荷约定。实车电控是否已按本版发送、实际扣费和机构反馈是否正确，仍需联合验收。

## 话题名与方向

下列是 **LibXR话题名**，名称区分大小写，前面不带`/`。使用当前`libxr_def_domain`域、USB CDC串口；上位机默认`/dev/ttyACM0`，波特率参数115200。电控发送侧使用SharedTopicClient，接收侧使用SharedTopic，按自身模块实例化方式接入。

| LibXR话题名 | 方向 | 载荷类型 | payload字节数 | ROS2接口及含义 |
|---|---|---|---:|---|
| `sentry_ref` | 电控→上位机 | `RefereePackWire` | 310 | `/referee/summary`，完整业务状态快照 |
| `fold_state` | 电控→上位机 | `uint8_t` | 1 | `/fold_state`，0未知/1折叠中/2已折叠/3展开中/4已展开 |
| `sentry_buy_bullet_num` | 上位机→电控 | `uint16_t` | 2 | `/ref_tx.buy_bullet_num`，非远程累计兑换弹量目标 |
| `sentry_remote_buy_bullet_times` | 上位机→电控 | `uint16_t` | 2 | `/ref_tx.remote_buy_bullet_times`，远程买弹累计次数目标 |
| `sentry_remote_buy_hp_times` | 上位机→电控 | `uint16_t` | 2 | `/ref_tx.remote_buy_hp_times`，远程买血累计次数目标 |
| `sentry_state` | 上位机→电控 | `uint8_t` | 1 | `/ref_tx.state`，目标姿态1..6 |
| `chassis_mode` | 双向 | `uint8_t mode` | 1 | 上位机请求模式，电控回传当前模式。0 RELAX / 1 INDEPENDENT / 2 ROTOR / 3 FOLLOW |
| `fold_cmd` | 上位机→电控 | `uint8_t` | 1 | `/fold_cmd`，0保持/1折叠/2展开 |
| `gimbal_scan_cmd`（名称待定） | 上位机→电控 | 角度（类型、单位待定） | 待定 | 让云台转这个角度找目标；电控不回反馈。2026-11-30 新增需求，已暂停（等用户看过自瞄源码后再定），线协议待电控确认，见 [decision-logic.md](decision-logic.md) 2.6 节 |

## 购买和成功反馈

- 三项购买目标都是本局累计绝对值；相同目标会持续重复发送，相同目标不得再次兑换扣费，不能按收件条数购买。
- `exchanged_bullet_num`只计非远程成功兑换弹量；两项远程成功次数分别由`exchanged_bullet_times`、`exchanged_blood_times`返回，全部包括操作手直接购买。
- 成功反馈表示确认兑换成功、扣费完成；请求已收到或已转发均不算成功。约6秒后实际血量或可用弹量到账是另一个事件，不等待实际到账才推进次数。
- 上位机目标：远程买弹=`exchanged_bullet_times+1`；远程买血=`exchanged_blood_times+1`；增益点买N发=`exchanged_bullet_num+N`。远程次数是uint16累计值，不按15次回绕。
- 确认兑换成功后及时通过`sentry_ref`上报。A从首次ROS发布命令起使用1.1秒结果窗口；这不规定电控与裁判系统之间的发包节奏，也不要求提前宣告成功。
- 例：买弹成功次数300、买血成功次数513，下一次目标分别为301、514。购买字段与姿态不能互相覆盖。
- 本局开始累计值从0起；电控或上位机进程重启不能当作新局自行清零，累计值保持和恢复方式由电控实现。
- uint16容量0..65535。上位机不截断目标，加法超出类型容量时请求失败，不发送回绕值。

`current_state`回读基础姿态1进攻/2防御/3移动，电控保证其为1..3，开局默认3移动；0不是本接口的未知值或保持指令。`posture_strengthened`单独返回0/1；下发`sentry_state`为1进攻、2防御、3移动、4强化进攻、5强化防御、6强化移动。A按有效基础姿态加上强化偏移3编码；若`current_state`不在1..3（如尚未建立或回读0），基线姿态发0（对齐27BT_UC，不下发虚假姿态码，桥跳过`sentry_state`且不刷告警）。持续相同姿态目标按维持目标处理。复活由电控自动处理，上位机无复活指令。

## `sentry_ref`完整载荷

多字节整数小端，float为4字节IEEE754，紧凑排列无填充，bool在线上为1字节uint8的0/1。
字段顺序与最新版 `RefereeSummary.msg` 的数据字段声明顺序完全一致，共116个字段、310字节。
数组按字段连续存放，数组元素依次为敌方1号重装、3号步兵、4号步兵、7号哨兵。
桥逐字段转发，不生成时间戳、不推导未知标志、不计算缺失数据；`ally_7_hp` 也是独立接收的字段。
未知值按消息注释由电控提供，桥原样转发。`EVENT_*` 是编号常量，不占载荷；事件只传最后三个字节。
例如 `latest_event_id=7, latest_event_param_1=2, latest_event_param_2=0` 表示R侧基地改为蓝方临时控制。

长度与当前布局不符的载荷会被丢弃，不提供旧字段兼容映射；电控与桥须同步使用本版载荷。
完整可复制C结构体见本文末尾，与桥的 [referee_pack.hpp](../src/ros2_libxr/include/ros2_libxr/referee_pack.hpp) 一致。
下表偏移从 **LibXR payload起点** 计；完整含义、取值和单位以消息注释为准。

| payload偏移 | 字段 | C类型 | 字节数 | 含义 |
|---:|---|---|---:|---|
| 0 | `referee_alive` | `uint8_t` | 1 | 裁判链路可用性：己方哨兵 |
| 1 | `game_progress` | `uint8_t` | 1 | 比赛阶段：整场比赛 |
| 2 | `stage_remain_time` | `uint16_t` | 2 | 当前比赛阶段剩余时间，单位 s |
| 4 | `robot_level` | `uint8_t` | 1 | 机器人等级：己方哨兵 |
| 5 | `remain_hp` | `uint16_t` | 2 | 当前血量：己方哨兵 |
| 7 | `max_hp` | `uint16_t` | 2 | 最大血量：己方哨兵 |
| 9 | `exchanged_bullet_num` | `uint16_t` | 2 | 非远程方式兑换得到的 17mm 允许发弹量：己方哨兵 |
| 11 | `exchanged_bullet_times` | `uint16_t` | 2 | 远程兑换允许发弹量成功次数：己方哨兵 |
| 13 | `exchanged_blood_times` | `uint16_t` | 2 | 远程兑换血量成功次数：己方哨兵 |
| 15 | `current_state` | `uint8_t` | 1 | 基础姿态：己方哨兵 |
| 16 | `own_mech_state` | `uint8_t` | 1 | 己方能量机关当前是否具备进入“正在激活”状态的条件 |
| 17 | `out_of_combat` | `uint8_t` | 1 | 己方哨兵当前是否处于脱战状态 |
| 18 | `team_allowance_left` | `uint16_t` | 2 | 己方队伍剩余可兑换的 17mm 允许发弹量（65535 表示未知） |
| 20 | `posture_strengthened` | `uint8_t` | 1 | 己方哨兵当前是否处于强化姿态 |
| 21 | `attack_pose_remain_s` | `uint8_t` | 1 | 己方哨兵进入进攻姿态后，弱化前剩余时间，单位 s |
| 22 | `defence_pose_remain_s` | `uint8_t` | 1 | 己方哨兵进入防御姿态后，弱化前剩余时间，单位 s |
| 23 | `move_pose_remain_s` | `uint8_t` | 1 | 己方哨兵进入移动姿态后，弱化前剩余时间，单位 s |
| 24 | `strengthened_attack_remain_s` | `uint8_t` | 1 | 己方哨兵当前强化进攻姿态剩余时间，单位 s |
| 25 | `strengthened_defence_remain_s` | `uint8_t` | 1 | 己方哨兵当前强化防御姿态剩余时间，单位 s |
| 26 | `strengthened_move_remain_s` | `uint8_t` | 1 | 己方哨兵当前强化移动姿态剩余时间，单位 s |
| 27 | `bullet_17_remain` | `uint16_t` | 2 | 17mm 剩余允许发弹量：己方哨兵 |
| 29 | `ally_base_hp` | `uint16_t` | 2 | 当前血量：己方基地 |
| 31 | `ally_1_hp` | `uint16_t` | 2 | 当前血量：己方 1 号重装机器人 |
| 33 | `ally_3_hp` | `uint16_t` | 2 | 当前血量：己方 3 号步兵机器人 |
| 35 | `ally_4_hp` | `uint16_t` | 2 | 当前血量：己方 4 号步兵机器人 |
| 37 | `ally_7_hp` | `uint16_t` | 2 | 当前血量：己方 7 号哨兵机器人 |
| 39 | `enemy_base_hp` | `uint16_t` | 2 | 当前血量：敌方基地 |
| 41 | `outpost_r_hp` | `uint16_t` | 2 | 当前血量：场地 R 侧前哨 |
| 43 | `outpost_b_hp` | `uint16_t` | 2 | 当前血量：场地 B 侧前哨 |
| 45 | `damage_difference` | `int16_t` | 2 | 己方总伤害减敌方总伤害 |
| 47 | `remaining_gold_coin` | `uint16_t` | 2 | 剩余金币：己方 |
| 49 | `ally_control_degree` | `uint16_t` | 2 | 累计控制度：己方 |
| 51 | `enemy_control_degree` | `uint16_t` | 2 | 累计控制度：敌方 |
| 53 | `supply_zone_active` | `uint8_t` | 1 | 己方补给区是否激活 |
| 54 | `small_energy_state` | `uint8_t` | 1 | 己方小能量机关状态 |
| 55 | `big_energy_state` | `uint8_t` | 1 | 己方大能量机关状态 |
| 56 | `fortress_r_state` | `uint8_t` | 1 | R 侧堡垒增益点状态，以己方视角解释 |
| 57 | `fortress_b_state` | `uint8_t` | 1 | B 侧堡垒增益点状态，以己方视角解释 |
| 58 | `base_gain_r_state` | `uint8_t` | 1 | R 侧基地增益点状态，以己方视角解释 |
| 59 | `base_gain_b_state` | `uint8_t` | 1 | B 侧基地增益点状态，以己方视角解释 |
| 60 | `own_highland_gain` | `uint8_t` | 1 | 己方制高点增益点是否激活 |
| 61 | `central_highland_r_state` | `uint8_t` | 1 | R 侧中央高地增益点状态，以己方视角解释 |
| 62 | `central_highland_b_state` | `uint8_t` | 1 | B 侧中央高地增益点状态，以己方视角解释 |
| 63 | `outpost_gain_r_state` | `uint8_t` | 1 | R 侧前哨增益点状态，以己方视角解释 |
| 64 | `outpost_gain_b_state` | `uint8_t` | 1 | B 侧前哨增益点状态，以己方视角解释 |
| 65 | `outpost_r_control` | `uint8_t` | 1 | R 侧前哨当前控制状态，以己方视角解释 |
| 66 | `outpost_b_control` | `uint8_t` | 1 | B 侧前哨当前控制状态，以己方视角解释 |
| 67 | `base_r_control` | `uint8_t` | 1 | R 侧基地当前控制状态，以己方视角解释 |
| 68 | `base_b_control` | `uint8_t` | 1 | B 侧基地当前控制状态，以己方视角解释 |
| 69 | `heavy_x` | `float` | 4 | 位置 x：己方 1 号重装机器人 |
| 73 | `heavy_y` | `float` | 4 | 位置 y：己方 1 号重装机器人 |
| 77 | `standard_3_x` | `float` | 4 | 位置 x：己方 3 号步兵机器人 |
| 81 | `standard_3_y` | `float` | 4 | 位置 y：己方 3 号步兵机器人 |
| 85 | `standard_4_x` | `float` | 4 | 位置 x：己方 4 号步兵机器人 |
| 89 | `standard_4_y` | `float` | 4 | 位置 y：己方 4 号步兵机器人 |
| 93 | `map_target_x` | `float` | 4 | 操作手指定的目标点 x：发送给己方哨兵 |
| 97 | `map_target_y` | `float` | 4 | 操作手指定的目标点 y：发送给己方哨兵 |
| 101 | `enemy_x` | `float[4]` | 16 | 敌方 1、3、4、7 号机器人 x 坐标 |
| 117 | `enemy_y` | `float[4]` | 16 | 敌方 1、3、4、7 号机器人 y 坐标 |
| 133 | `enemy_hp` | `uint16_t[4]` | 8 | 敌方 1、3、4、7 号机器人当前血量 |
| 141 | `enemy_bullet_17_remain` | `uint16_t[4]` | 8 | 敌方 1、3、4、7 号机器人剩余 17mm 允许发弹量 |
| 149 | `enemy_healing_buff` | `uint8_t[4]` | 4 | 敌方 1、3、4、7 号机器人回血增益 |
| 153 | `enemy_cooling_buff` | `uint16_t[4]` | 8 | 敌方 1、3、4、7 号机器人射击热量冷却增益 |
| 161 | `enemy_defence_buff` | `uint8_t[4]` | 4 | 敌方 1、3、4、7 号机器人防御增益百分比 |
| 165 | `enemy_neg_defence` | `uint8_t[4]` | 4 | 敌方 1、3、4、7 号机器人负防御增益百分比 |
| 169 | `enemy_attack_buff` | `uint16_t[4]` | 8 | 敌方 1、3、4、7 号机器人攻击增益百分比 |
| 177 | `enemy_major_status` | `uint8_t[4]` | 4 | 敌方 1、3、4、7 号机器人主要状态 |
| 181 | `enemy_sentry_posture` | `uint8_t` | 1 | 敌方哨兵当前姿态 |
| 182 | `enemy_coins_remaining` | `uint16_t` | 2 | 敌方剩余金币 |
| 184 | `enemy_coins_cumulative` | `uint16_t` | 2 | 敌方累计获得金币 |
| 186 | `total_damage_ally` | `uint32_t` | 4 | 累计总伤害：己方 |
| 190 | `total_damage_enemy` | `uint32_t` | 4 | 累计总伤害：敌方 |
| 194 | `ally_1_bullet_remaining` | `int32_t` | 4 | 己方 1 号重装机器人剩余累计允许发弹量 |
| 198 | `ally_3_bullet_remaining` | `int32_t` | 4 | 己方 3 号步兵机器人剩余累计允许发弹量 |
| 202 | `ally_4_bullet_remaining` | `int32_t` | 4 | 己方 4 号步兵机器人剩余累计允许发弹量 |
| 206 | `ally_base_status` | `uint8_t` | 1 | 己方基地防御状态 |
| 207 | `ally_base_shield` | `uint8_t` | 1 | 己方基地阵地控制状态 |
| 208 | `enemy_base_status` | `uint8_t` | 1 | 敌方基地防御状态 |
| 209 | `enemy_base_shield` | `uint8_t` | 1 | 敌方基地阵地控制状态 |
| 210 | `ally_fortress_mechanism_active` | `uint8_t` | 1 | 己方堡垒正在被敌方激活 |
| 211 | `ally_fortress_mechanism_time` | `int32_t` | 4 | 己方堡垒被敌方激活的计时，单位 s |
| 215 | `enemy_fortress_mechanism_active` | `uint8_t` | 1 | 敌方堡垒正在被己方激活 |
| 216 | `enemy_fortress_mechanism_time` | `int32_t` | 4 | 敌方堡垒被己方激活的计时，单位 s |
| 220 | `outpost_r_mechanism_active` | `uint8_t` | 1 | R 侧前哨阵地特殊机制是否正在生效 |
| 221 | `outpost_r_mechanism_time` | `int32_t` | 4 | R 侧前哨阵地激活计时 |
| 225 | `outpost_b_mechanism_active` | `uint8_t` | 1 | B 侧前哨阵地特殊机制是否正在生效 |
| 226 | `outpost_b_mechanism_time` | `int32_t` | 4 | B 侧前哨阵地激活计时 |
| 230 | `r_mechanism_active` | `uint8_t` | 1 | R 侧基地阵地特殊机制是否正在生效 |
| 231 | `r_mechanism_time` | `int32_t` | 4 | R 侧基地阵地激活计时 |
| 235 | `b_mechanism_active` | `uint8_t` | 1 | B 侧基地阵地特殊机制是否正在生效 |
| 236 | `b_mechanism_time` | `int32_t` | 4 | B 侧基地阵地激活计时 |
| 240 | `injury_total_damage` | `uint32_t` | 4 | 己方哨兵本次存活期间受到的累计总伤害 |
| 244 | `injury_killer_robot_id` | `uint16_t` | 2 | 击杀己方哨兵的机器人编号 |
| 246 | `out_of_combat_countdown` | `uint32_t` | 4 | 己方哨兵脱战状态倒计时 |
| 250 | `can_remote_heal` | `uint8_t` | 1 | 己方哨兵当前是否允许远程补血 |
| 251 | `can_remote_ammo` | `uint8_t` | 1 | 己方哨兵当前是否允许远程补弹 |
| 252 | `buff_robot_id` | `uint16_t` | 2 | Buff 所属机器人编号 |
| 254 | `buff_type` | `uint8_t` | 1 | Buff 类型 |
| 255 | `buff_level` | `int32_t` | 4 | Buff 增益值 |
| 259 | `buff_max_time` | `uint32_t` | 4 | 这种 Buff 的最大持续时间 |
| 263 | `buff_left_time` | `uint32_t` | 4 | 这种 Buff 当前剩余时间 |
| 267 | `tech_core_max_difficulty` | `uint32_t` | 4 | 己方当前可选择的最高科技核心装配难度 |
| 271 | `tech_core_basic_state` | `uint32_t` | 4 | 己方科技核心基础状态 |
| 275 | `tech_core_putin_state` | `uint32_t` | 4 | 己方能量单元放入状态 |
| 279 | `tech_core_move_state` | `uint32_t` | 4 | 己方能量单元平移状态 |
| 283 | `tech_core_rotate_state` | `uint32_t` | 4 | 己方能量单元旋转状态 |
| 287 | `enemy_tech_core_status` | `uint32_t` | 4 | 敌方科技核心状态 |
| 291 | `tech_core_remain_time_all` | `uint32_t` | 4 | 己方四级装配总剩余时间 |
| 295 | `tech_core_remain_time_step` | `uint32_t` | 4 | 己方当前单个装配步骤的剩余时间 |
| 299 | `latest_event_id` | `uint8_t` | 1 | 最近一次全局事件类型 |
| 300 | `latest_event_param_1` | `uint8_t` | 1 | 最近一次全局事件的第一个参数 |
| 301 | `latest_event_param_2` | `uint8_t` | 1 | 最近一次全局事件的第二个参数 |
| 302 | `self_17mm_barrel_heat` | `uint16_t` | 2 | 己方 17mm 枪管当前热量 |
| 304 | `self_shooter_barrel_heat_limit` | `uint16_t` | 2 | 己方枪管热量上限 |
| 306 | `self_shooter_barrel_cooling_value` | `uint16_t` | 2 | 己方枪管基础冷却率 |
| 308 | `self_cooling_buff` | `uint16_t` | 2 | 己方当前射击热量冷却增益 |

## A 的请求、发送与结果判定

A 订阅 `/referee/summary` 与 `/referee/intent`，发布 `/referee/state`、`/referee/result` 与 `/ref_tx`。请求与结果的话题、字段语义见 [decision-logic.md](decision-logic.md) 第 3.2 节与第 5.4 节；本节是 A 内部队列、发送节奏和判定规则的设计基线。

### 请求与队列

一条请求包含 `request_id`、`operation` 和该动作有效载荷。三条独立 FIFO 为 ammo/hp/posture，每槽一个活动请求，槽内串行、槽间并行；不是总共只容纳三条请求。

| operation | 槽 | 队首激活时生成一次的目标 |
|---|---|---|
| REMOTE_AMMO | ammo | remote_buy_bullet_times = exchanged_bullet_times + 1 |
| LOCAL_AMMO | ammo | buy_bullet_num = exchanged_bullet_num + ammo_amount |
| REMOTE_HP | hp | remote_buy_hp_times = exchanged_blood_times + 1 |
| POSTURE | posture | state = posture + (strengthened ? 3 : 0) |

远程买弹和增益点买弹通过 operation 区分。队首激活时按最新回读冻结目标；不在排队时提前计算，也不在每次重发时继续加一。LOCAL_AMMO 增量须为正且为 10 的整数倍。次数为 uint16，不设 15 次上限、不模 16 回绕；仅超出接口类型容量时失败。

电控保证基础姿态回读 `current_state` 始终为 1 进攻/2 防御/3 移动，开局默认 3 移动；0 没有"未知"或"保持"的接口含义。A 按这一前提合成 1..6 命令；当 `current_state` 不在 1..3 时基线姿态发 0（对齐 27BT_UC），避免算出虚假姿态码。

同 `request_id` 同有效载荷不重复入队；已终态则重发原结果；同 ID 改载荷忽略并警告。去重记录进程内保存、不淘汰，进程重启不保留。

### 发送与判定

首份 summary 前请求可排队，但不发命令、不计时。比赛阶段为 4 且已收到首份裁判状态后，A 每 33.3 ms 发送完整四字段命令，队列空也发送当前累计目标；活动字段用冻结目标，其余取最新回读。非比赛阶段清理未完成任务（FAILED 收尾）及队列，停止命令发送，但继续转发裁判状态；新一局按下位机归零后的回读重新开始，`request_id` 继续递增。发送与 D 的决策树 tick 解耦，决策树重建不停止 A。

窗口从该请求首次发布 `/ref_tx` 起计 1.1 秒，排队时间不计。购买至少发送一次后，观察到相应成功累计值达到目标即 SUCCEEDED；姿态须基础姿态与强化标志都匹配，已匹配可直接幂等成功。超时或参数不可表达为 FAILED。收到新 summary 时先结束已超时请求，迟到回读不能改写终态。

成功累计表示电控确认兑换扣费完成，含操作手直接购买；不等待实际 HP 或弹量到账。SUCCEEDED 不证明交易由本请求独立造成。六项姿态剩余秒仅原样提供，不据其递减量判断成功。

请求超时 FAILED 后，A 移除该活动请求，停止维持它的固定目标。若本槽没有后继请求，相关命令字段恢复为最新回读值；若已有后继请求，则按最新回读激活后继并发送新目标。例：回读买血 5 次、请求目标 6 次，超时且没有后继时，后续发送值恢复为 5。这只是 A 后续发送值的变化，不代表电控已取消此前收到的请求，也不表示已完成的扣费会撤回；窗口外仍可能兑换成功，原 FAILED 终态不改写。A 无自动重试，D 如需再请求必须用新编号。

参数非法或累计目标超出字段容量时，A 在生成有效目标前拒绝请求，返回 FAILED、`target_value=0`。这里的 0 是失败报告中"未生成有效目标"的默认值，不能解释为累计目标清零，也不会作为该请求的零目标下发电控；已经生成并发送目标的请求若超时，FAILED 报告仍携带原固定目标。接收方应结合失败场景解释 `target_value`，不能仅凭它为 0 就认定发生了购买或清零。

### BBT 的复活

复活由电控发送，决策不发复活请求（2026-11-30 用户确认，见 [decision-logic.md](decision-logic.md) 第 2.5 节）。上位机线协议不增加复活指令：`RefereeIntent.operation` 仍只有 REMOTE_AMMO、LOCAL_AMMO、REMOTE_HP、POSTURE 四种，裁判载荷里也没有复活资格字段。27BT-UC 线协议也是这样处理的。

## BBT 消费的 ROS 端点

桥到上位机的裁判话题只有 `/referee/summary`；A 发布的 `/referee/state`、`/referee/intent`、`/referee/result`、`/ref_tx` 以及 B、C 的全部端点见 [decision-logic.md](decision-logic.md) 第 5.4 节，本文不重复。桥侧的底盘模式与折叠转发：

| ROS话题 | 类型 | 发布方→订阅方 | 内容 |
|---|---|---|---|
| `/chassis_mode_cmd` | `std_msgs/UInt8` | B→桥 | 请求底盘模式，0/1/2/3 对应 RELAX/INDEPENDENT/ROTOR/FOLLOW；桥原样转发到 LibXR 话题 `chassis_mode` |
| `/chassis_mode` | `std_msgs/UInt8` | 桥→B | 电控回传的当前实际模式，仅 0..3 发布 |
| `/fold_cmd` | `std_msgs/UInt8` | B→桥 | 0 保持/1 折叠/2 展开 |
| `/fold_state` | `std_msgs/UInt8` | 桥→B | 0 未知/1 折叠中/2 已折叠/3 展开中/4 已展开 |
| `/gimbal_scan_cmd`（名称待定） | `std_msgs/Float32`（待定） | C→桥 | 让云台转指定角度找目标的角度；桥转发到 LibXR 话题，线协议待定，电控不回反馈（2026-11-30 新增需求，已暂停） |

## LibXR传输格式

当前桥使用LibXR v1：16字节头+payload+1字节尾CRC8。头依次为前缀1字节、长度LE24、话题CRC32 LE32、时间戳微秒LE48、版本1字节、头CRC8；版本1，前缀0x5A。头CRC8覆盖前15字节，尾CRC8覆盖头和payload。CRC8反射多项式0x8C、初值0xFF；话题CRC32反射多项式0xEDB88320、初值0xFFFFFFFF、无最终取反。

电控使用同版本LibXR原生封包。完整`sentry_ref`包327字节，其中payload310字节；这些是LibXR传输信息，不能用于判断兑换成功。

## 电控联合验收清单

- [ ] 按下表顺序填充完整310字节载荷，116个字段；敌方数组顺序为1/3/4/7，未知值按消息定义填写。
- [ ] 电控发送`sentry_ref`、`fold_state`、`chassis_mode`，接收表中6条命令话题，字节序、类型、顺序两端一致。
- [ ] 远程次数300/513正确上报，目标301/514按两字节接收；重复目标不重复扣费，操作手购买也计入累计。
- [ ] 云台转动找目标的角度指令（2026-11-30 新增，已暂停）：恢复后等话题名、载荷和电控侧行为确定再加入验收；电控不回反馈。
- [ ] 确认扣费后及时更新累计反馈；实际血量/弹量稍后到账不阻塞成功计数。
- [ ] 同帧购买与姿态不互相覆盖，基础姿态及强化标志真实回读；折叠反馈表示真实机构状态。
- [ ] 进程重启不擅自清零本局累计，跨局由电控正确切换；不发送溢出回绕目标。

桥的伪终端测试覆盖新版完整载荷、未知值、事件参数、负数计时、旧长度拒绝，以及远程大次数、姿态和折叠映射；以上实机清单尚未据此勾选。电控工程不在本仓库内。

## 可复制的电控C结构体

以下代码对应上表，编译时须使用IEEE754 32位float和小端平台。它只定义LibXR业务载荷。

```c
#pragma once
#include <stdint.h>

// 小端；float 为 IEEE754 binary32；bool 使用 uint8_t 0/1。
#pragma pack(push, 1)
typedef struct {
  uint8_t referee_alive;
  uint8_t game_progress;
  uint16_t stage_remain_time;
  uint8_t robot_level;
  uint16_t remain_hp;
  uint16_t max_hp;
  uint16_t exchanged_bullet_num;
  uint16_t exchanged_bullet_times;
  uint16_t exchanged_blood_times;
  uint8_t current_state;
  uint8_t own_mech_state;
  uint8_t out_of_combat;
  uint16_t team_allowance_left;
  uint8_t posture_strengthened;
  uint8_t attack_pose_remain_s;
  uint8_t defence_pose_remain_s;
  uint8_t move_pose_remain_s;
  uint8_t strengthened_attack_remain_s;
  uint8_t strengthened_defence_remain_s;
  uint8_t strengthened_move_remain_s;
  uint16_t bullet_17_remain;
  uint16_t ally_base_hp;
  uint16_t ally_1_hp;
  uint16_t ally_3_hp;
  uint16_t ally_4_hp;
  uint16_t ally_7_hp;
  uint16_t enemy_base_hp;
  uint16_t outpost_r_hp;
  uint16_t outpost_b_hp;
  int16_t damage_difference;
  uint16_t remaining_gold_coin;
  uint16_t ally_control_degree;
  uint16_t enemy_control_degree;
  uint8_t supply_zone_active;
  uint8_t small_energy_state;
  uint8_t big_energy_state;
  uint8_t fortress_r_state;
  uint8_t fortress_b_state;
  uint8_t base_gain_r_state;
  uint8_t base_gain_b_state;
  uint8_t own_highland_gain;
  uint8_t central_highland_r_state;
  uint8_t central_highland_b_state;
  uint8_t outpost_gain_r_state;
  uint8_t outpost_gain_b_state;
  uint8_t outpost_r_control;
  uint8_t outpost_b_control;
  uint8_t base_r_control;
  uint8_t base_b_control;
  float heavy_x;
  float heavy_y;
  float standard_3_x;
  float standard_3_y;
  float standard_4_x;
  float standard_4_y;
  float map_target_x;
  float map_target_y;
  float enemy_x[4];
  float enemy_y[4];
  uint16_t enemy_hp[4];
  uint16_t enemy_bullet_17_remain[4];
  uint8_t enemy_healing_buff[4];
  uint16_t enemy_cooling_buff[4];
  uint8_t enemy_defence_buff[4];
  uint8_t enemy_neg_defence[4];
  uint16_t enemy_attack_buff[4];
  uint8_t enemy_major_status[4];
  uint8_t enemy_sentry_posture;
  uint16_t enemy_coins_remaining;
  uint16_t enemy_coins_cumulative;
  uint32_t total_damage_ally;
  uint32_t total_damage_enemy;
  int32_t ally_1_bullet_remaining;
  int32_t ally_3_bullet_remaining;
  int32_t ally_4_bullet_remaining;
  uint8_t ally_base_status;
  uint8_t ally_base_shield;
  uint8_t enemy_base_status;
  uint8_t enemy_base_shield;
  uint8_t ally_fortress_mechanism_active;
  int32_t ally_fortress_mechanism_time;
  uint8_t enemy_fortress_mechanism_active;
  int32_t enemy_fortress_mechanism_time;
  uint8_t outpost_r_mechanism_active;
  int32_t outpost_r_mechanism_time;
  uint8_t outpost_b_mechanism_active;
  int32_t outpost_b_mechanism_time;
  uint8_t r_mechanism_active;
  int32_t r_mechanism_time;
  uint8_t b_mechanism_active;
  int32_t b_mechanism_time;
  uint32_t injury_total_damage;
  uint16_t injury_killer_robot_id;
  uint32_t out_of_combat_countdown;
  uint8_t can_remote_heal;
  uint8_t can_remote_ammo;
  uint16_t buff_robot_id;
  uint8_t buff_type;
  int32_t buff_level;
  uint32_t buff_max_time;
  uint32_t buff_left_time;
  uint32_t tech_core_max_difficulty;
  uint32_t tech_core_basic_state;
  uint32_t tech_core_putin_state;
  uint32_t tech_core_move_state;
  uint32_t tech_core_rotate_state;
  uint32_t enemy_tech_core_status;
  uint32_t tech_core_remain_time_all;
  uint32_t tech_core_remain_time_step;
  uint8_t latest_event_id;
  uint8_t latest_event_param_1;
  uint8_t latest_event_param_2;
  uint16_t self_17mm_barrel_heat;
  uint16_t self_shooter_barrel_heat_limit;
  uint16_t self_shooter_barrel_cooling_value;
  uint16_t self_cooling_buff;
} RefereePackWire;
#pragma pack(pop)

#if defined(__cplusplus)
static_assert(sizeof(float) == 4, "float must be 4 bytes");
static_assert(sizeof(RefereePackWire) == 310, "sentry_ref payload must be 310 bytes");
#else
_Static_assert(sizeof(float) == 4, "float must be 4 bytes");
_Static_assert(sizeof(RefereePackWire) == 310, "sentry_ref payload must be 310 bytes");
#endif
```
