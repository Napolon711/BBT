# A 的裁判业务状态 /referee/state：己方决策坐标；红蓝字段已映射为 own/enemy。
# 绝对位置在 A 按 own_team 转换一次；兑换资格由决策判断。
#
# 数据只分组一次，同一信息不重复。
# 数组统一顺序：敌方 1 号重装、敌方 3 号步兵、
# 敌方 4 号步兵、敌方 7 号哨兵。
# 不传服务器同步时间、桥发布时间或事件接收时间。
# Custom Control 中只保留哨兵无法通过常规裁判链路和敌方位置数据直接获得的信息。

# =====================================================================
# 一、哨兵直接从裁判系统获得的数据
# =====================================================================

# 裁判链路可用性：己方哨兵
# true：下位机判断当前裁判数据有效
# false：裁判链路不可用，其他裁判字段可能为最后已知值
bool referee_alive

# 比赛阶段：整场比赛
# 0 未开始
# 1 准备阶段
# 2 裁判系统自检
# 3 比赛倒计时
# 4 比赛中
# 5 比赛结算
uint8 game_progress

# 当前比赛阶段剩余时间，单位 s
uint16 stage_remain_time

# 机器人等级：己方哨兵
uint8 robot_level

# 当前血量：己方哨兵
uint16 remain_hp

# 最大血量：己方哨兵
uint16 max_hp

# 非远程方式兑换得到的 17mm 允许发弹量：己方哨兵
uint16 exchanged_bullet_num

# 远程兑换允许发弹量成功次数：己方哨兵
uint16 exchanged_bullet_times

# 远程兑换血量成功次数：己方哨兵
uint16 exchanged_blood_times

# 基础姿态：己方哨兵
# 1 进攻姿态
# 2 防御姿态
# 3 移动姿态
uint8 current_state

# 己方能量机关当前是否具备进入“正在激活”状态的条件
bool own_mech_state

# 己方哨兵当前是否处于脱战状态
bool out_of_combat

# 己方队伍剩余可兑换的 17mm 允许发弹量
uint16 team_allowance_left

# 己方哨兵当前是否处于强化姿态
bool posture_strengthened

# 己方哨兵进入进攻姿态后，弱化前剩余时间，单位 s
uint8 attack_pose_remain_s

# 己方哨兵进入防御姿态后，弱化前剩余时间，单位 s
uint8 defence_pose_remain_s

# 己方哨兵进入移动姿态后，弱化前剩余时间，单位 s
uint8 move_pose_remain_s

# 己方哨兵当前强化进攻姿态剩余时间，单位 s
uint8 strengthened_attack_remain_s

# 己方哨兵当前强化防御姿态剩余时间，单位 s
uint8 strengthened_defence_remain_s

# 己方哨兵当前强化移动姿态剩余时间，单位 s
uint8 strengthened_move_remain_s

# 17mm 剩余允许发弹量：己方哨兵
uint16 bullet_17_remain

# 己方 17mm 枪管当前热量
uint16 self_17mm_barrel_heat

# 己方枪管热量上限
uint16 self_shooter_barrel_heat_limit

# 己方枪管基础冷却率
uint16 self_shooter_barrel_cooling_value

# 己方当前射击热量冷却增益
uint16 self_cooling_buff

# 当前血量：己方基地
uint16 ally_base_hp

# 当前血量：己方 1 号重装机器人
uint16 ally_1_hp

# 当前血量：己方 3 号步兵机器人
uint16 ally_3_hp

# 当前血量：己方 4 号步兵机器人
uint16 ally_4_hp

# 当前血量：己方 7 号哨兵机器人
uint16 ally_7_hp

# 当前血量：敌方基地
uint16 enemy_base_hp

# 当前血量：己侧前哨（蓝方已由 A 换边）
# own 只表示前哨位于己方开局一侧，不表示控制方
uint16 outpost_own_hp

# 当前血量：对侧前哨（蓝方已由 A 换边）
# enemy 只表示前哨位于对方开局一侧，不表示控制方
uint16 outpost_enemy_hp

# 己方总伤害减敌方总伤害
int16 damage_difference

# 剩余金币：己方
uint16 remaining_gold_coin

# 累计控制度：己方
uint16 ally_control_degree

# 累计控制度：敌方
uint16 enemy_control_degree

# 己方补给区是否激活
# 不表示己方机器人是否正站在补给区内
uint8 supply_zone_active

# 己方小能量机关状态
# 0 未激活
# 1 已激活
# 2 正在激活
uint8 small_energy_state

# 己方大能量机关状态
# 0 未激活
# 1 已激活
# 2 正在激活
uint8 big_energy_state

# 己侧堡垒增益点状态，以己方视角解释
# own 表示己方模板对应侧
# 0 未激活
# 1 己方激活
# 2 敌方激活
# 3 双方同时激活
# 4 己方未控制对应阵地，状态不适用
uint8 fortress_own_state

# 对侧堡垒增益点状态，以己方视角解释
# enemy 表示对方模板对应侧
# 0 未激活
# 1 己方激活
# 2 敌方激活
# 3 双方同时激活
# 4 己方未控制对应阵地，状态不适用
uint8 fortress_enemy_state

# 己侧基地增益点状态，以己方视角解释
# 表示增益点由哪一方激活，不表示基地 HP
# 0 未激活
# 1 己方激活
# 2 敌方激活
# 3 双方同时激活
uint8 base_gain_own_state

# 对侧基地增益点状态，以己方视角解释
# 表示增益点由哪一方激活，不表示基地 HP
# 0 未激活
# 1 己方激活
# 2 敌方激活
# 3 双方同时激活
uint8 base_gain_enemy_state

# 己方制高点增益点是否激活
bool own_highland_gain

# 己侧中央高地增益点状态，以己方视角解释
# 0 未激活
# 1 己方激活
# 2 敌方激活
# 3 未被控制
uint8 central_highland_own_state

# 对侧中央高地增益点状态，以己方视角解释
# 0 未激活
# 1 己方激活
# 2 敌方激活
# 3 未被控制
uint8 central_highland_enemy_state

# 己侧前哨增益点状态，以己方视角解释
# 0 未激活
# 1 己方激活
# 2 敌方激活
# 3 双方同时激活
uint8 outpost_gain_own_state

# 对侧前哨增益点状态，以己方视角解释
# 0 未激活
# 1 己方激活
# 2 敌方激活
# 3 双方同时激活
uint8 outpost_gain_enemy_state

# 己侧前哨当前控制状态，以己方视角解释
# 0 己方完全控制
# 1 己方临时控制
# 2 己方未控制
uint8 outpost_own_control

# 对侧前哨当前控制状态，以己方视角解释
# 0 己方完全控制
# 1 己方临时控制
# 2 己方未控制
uint8 outpost_enemy_control

# 己侧基地当前控制状态，以己方视角解释
# 0 己方完全控制
# 1 己方临时控制
# 2 己方未控制
uint8 base_own_control

# 对侧基地当前控制状态，以己方视角解释
# 0 己方完全控制
# 1 己方临时控制
# 2 己方未控制
uint8 base_enemy_control

# 位置 x：己方 1 号重装机器人
# 己方决策坐标系 decision，单位 m；无有效定位或超过 1.0 s 未更新时为 IEEE 754 NaN（蓝方旋转后仍为 NaN）
float32 heavy_x

# 位置 y：己方 1 号重装机器人
# 己方决策坐标系 decision，单位 m；无有效定位或超过 1.0 s 未更新时为 IEEE 754 NaN（蓝方旋转后仍为 NaN）
float32 heavy_y

# 位置 x：己方 3 号步兵机器人
# 己方决策坐标系 decision，单位 m；无有效定位或超过 1.0 s 未更新时为 IEEE 754 NaN（蓝方旋转后仍为 NaN）
float32 standard_3_x

# 位置 y：己方 3 号步兵机器人
# 己方决策坐标系 decision，单位 m；无有效定位或超过 1.0 s 未更新时为 IEEE 754 NaN（蓝方旋转后仍为 NaN）
float32 standard_3_y

# 位置 x：己方 4 号步兵机器人
# 己方决策坐标系 decision，单位 m；无有效定位或超过 1.0 s 未更新时为 IEEE 754 NaN（蓝方旋转后仍为 NaN）
float32 standard_4_x

# 位置 y：己方 4 号步兵机器人
# 己方决策坐标系 decision，单位 m；无有效定位或超过 1.0 s 未更新时为 IEEE 754 NaN（蓝方旋转后仍为 NaN）
float32 standard_4_y

# =====================================================================
# 二、敌方机器人位置
# =====================================================================
# 己方决策坐标系 decision，单位 m。
# 数组顺序：敌方 1 号重装、敌方 3 号步兵、
# 敌方 4 号步兵、敌方 7 号哨兵。
# 协议没有位置置信度、position_known 或 visible 字段；
# 无有效定位或超过 1.0 s 未更新时为 IEEE 754 NaN（蓝方旋转后仍为 NaN）。

# 敌方 1、3、4、7 号机器人 x 坐标
float32[4] enemy_x

# 敌方 1、3、4、7 号机器人 y 坐标
float32[4] enemy_y

# =====================================================================
# 三、Custom Control
# =====================================================================

# 敌方 1、3、4、7 号机器人当前血量
# 65535 表示未知
uint16[4] enemy_hp

# 敌方 1、3、4、7 号机器人剩余 17mm 允许发弹量
# 65535 表示未知
uint16[4] enemy_bullet_17_remain

# 敌方 1、3、4、7 号机器人回血增益
# 数值表示每秒恢复最大血量的百分比
uint8[4] enemy_healing_buff

# 敌方 1、3、4、7 号机器人射击热量冷却增益
# 数值表示每秒额外增加的冷却值
uint16[4] enemy_cooling_buff

# 敌方 1、3、4、7 号机器人防御增益百分比
uint8[4] enemy_defence_buff

# 敌方 1、3、4、7 号机器人负防御增益百分比
# 表示易伤程度
uint8[4] enemy_neg_defence

# 敌方 1、3、4、7 号机器人攻击增益百分比
uint16[4] enemy_attack_buff

# 敌方 1、3、4、7 号机器人主要状态
# 0 存活
# 1 阵亡
# 2 无敌
# 3 无敌且弱化
# 255 未知
uint8[4] enemy_major_status

# 敌方哨兵当前姿态
# 1..6 为有效姿态
# 255 表示未知
uint8 enemy_sentry_posture

# 敌方剩余金币
uint16 enemy_coins_remaining

# 敌方累计获得金币
uint16 enemy_coins_cumulative

# 累计总伤害：己方
uint32 total_damage_ally

# 累计总伤害：敌方
uint32 total_damage_enemy

# 己方 1 号重装机器人剩余累计允许发弹量
int32 ally_1_bullet_remaining

# 己方 3 号步兵机器人剩余累计允许发弹量
int32 ally_3_bullet_remaining

# 己方 4 号步兵机器人剩余累计允许发弹量
int32 ally_4_bullet_remaining

# 己方基地防御状态
# 0 拥有 100% 防御增益
# 1 无 100% 防御增益，护甲未展开
# 2 无 100% 防御增益，护甲已展开
uint8 ally_base_status

# 己方基地阵地控制状态
# 1 己方完全控制
# 2 己方基地被敌方临时控制
uint8 ally_base_shield

# 敌方基地防御状态
# 0 拥有 100% 防御增益
# 1 无 100% 防御增益，护甲未展开
# 2 无 100% 防御增益，护甲已展开
uint8 enemy_base_status

# 敌方基地阵地控制状态
# 1 敌方完全控制
# 2 敌方基地被己方临时控制
uint8 enemy_base_shield

# 己方堡垒正在被敌方激活
# active 表示服务器当前下发了该特殊机制
bool ally_fortress_mechanism_active

# 己方堡垒被敌方激活的计时，单位 s
int32 ally_fortress_mechanism_time

# 敌方堡垒正在被己方激活
# active 表示服务器当前下发了该特殊机制
bool enemy_fortress_mechanism_active

# 敌方堡垒被己方激活的计时，单位 s
int32 enemy_fortress_mechanism_time

# 己侧前哨阵地特殊机制是否正在生效
bool outpost_own_mechanism_active

# 己侧前哨阵地激活计时
# 大于 0：己方推进激活
# 小于 0：敌方推进激活
# 等于 0：激活状态无变化
int32 outpost_own_mechanism_time

# 对侧前哨阵地特殊机制是否正在生效
bool outpost_enemy_mechanism_active

# 对侧前哨阵地激活计时
# 大于 0：己方推进激活
# 小于 0：敌方推进激活
# 等于 0：激活状态无变化
int32 outpost_enemy_mechanism_time

# 己侧基地阵地特殊机制是否正在生效
bool own_mechanism_active

# 己侧基地阵地激活计时
# 大于 0：己方推进激活
# 小于 0：敌方推进激活
# 等于 0：激活状态无变化
int32 own_mechanism_time

# 对侧基地阵地特殊机制是否正在生效
bool enemy_mechanism_active

# 对侧基地阵地激活计时
# 大于 0：己方推进激活
# 小于 0：敌方推进激活
# 等于 0：激活状态无变化
int32 enemy_mechanism_time

# 己方哨兵本次存活期间受到的累计总伤害
# 每次复活后重新累计
uint32 injury_total_damage

# 击杀己方哨兵的机器人编号
# 未检测到击杀者时为 0
uint16 injury_killer_robot_id

# 己方哨兵脱战状态倒计时
# 服务器以自定义终端数据下发
# 协议没有声明单位
uint32 out_of_combat_countdown

# 己方哨兵当前是否允许远程补血
# 表示当前资格，不是历史兑换次数
bool can_remote_heal

# 己方哨兵当前是否允许远程补弹
# 表示当前资格，不是历史兑换次数
bool can_remote_ammo

# Buff 所属机器人编号
# 1、3、4、7 为红方
# 101、103、104、107 为蓝方（固定归属阵营，不随观察方变化）
uint16 buff_robot_id

# Buff 类型
# 1 攻击增益
# 2 防御或负防御增益
# 3 射击热量冷却增益
# 4 底盘功率增益
# 5 回血增益
# 6 可兑换允许发弹量
# 7 地形跨越增益预备状态
uint8 buff_type

# Buff 增益值
# 类型 1、2、4、5 为百分比
# 类型 3 为每秒增加的热量冷却值
int32 buff_level

# 这种 Buff 的最大持续时间
uint32 buff_max_time

# 这种 Buff 当前剩余时间
uint32 buff_left_time

# 己方当前可选择的最高科技核心装配难度
uint32 tech_core_max_difficulty

# 己方科技核心基础状态
# 1 初始位置
# 2 运动中
# 3 已到达对应位姿
uint32 tech_core_basic_state

# 己方能量单元放入状态
# 0 未放入
# 1 已放入
uint32 tech_core_putin_state

# 己方能量单元平移状态
# 0 未完成平移
# 1 已完成平移
uint32 tech_core_move_state

# 己方能量单元旋转状态
# 0 未完成旋转
# 1 已完成旋转
uint32 tech_core_rotate_state

# 敌方科技核心状态
# 仅己方四级装配可用时有效
# 0 敌方没有正在装配
# 1 敌方正在装配非四级难度
# 2 敌方正在装配四级难度
uint32 enemy_tech_core_status

# 己方四级装配总剩余时间
uint32 tech_core_remain_time_all

# 己方当前单个装配步骤的剩余时间
uint32 tech_core_remain_time_step

# 没有新事件
uint8 EVENT_NONE=0

# 机器人被击杀
# param_1：被击杀者机器人编号
# param_2：击杀者机器人编号
uint8 EVENT_ROBOT_KILLED=1

# 前哨被摧毁
# param_1：11 表示红方前哨，111 表示蓝方前哨
uint8 EVENT_OUTPOST_DESTROYED=2

# 场地 R 侧前哨控制状态改变
# A 原样透传官方事件编号，不为蓝方互换
# param_1：
# 1 红方临时控制
# 2 红方完全控制
# 3 蓝方临时控制
# 4 蓝方完全控制
uint8 EVENT_R_OUTPOST_CONTROL_CHANGED=5

# 场地 B 侧前哨控制状态改变
# A 原样透传官方事件编号，不为蓝方互换
# param_1：
# 1 红方临时控制
# 2 红方完全控制
# 3 蓝方临时控制
# 4 蓝方完全控制
uint8 EVENT_B_OUTPOST_CONTROL_CHANGED=6

# 场地 R 侧基地控制方改变
# A 原样透传官方事件编号，不为蓝方互换
# param_1：
# 1 红方完全控制
# 2 蓝方临时控制
uint8 EVENT_R_BASE_CONTROL_CHANGED=7

# 场地 B 侧基地控制方改变
# A 原样透传官方事件编号，不为蓝方互换
# param_1：
# 1 蓝方完全控制
# 2 红方临时控制
uint8 EVENT_B_BASE_CONTROL_CHANGED=8

# 己方基地遭到攻击
# 无事件参数
uint8 EVENT_ALLY_BASE_ATTACKED=11

# 敌方所属前哨停止运行
# 无事件参数
uint8 EVENT_ENEMY_OUTPOST_STOPPED=12

# 敌方基地护甲展开
# 无事件参数
uint8 EVENT_ENEMY_BASE_ARMOR_DEPLOYED=13

# 最近一次全局事件类型
# 取值为上面的事件常量
uint8 latest_event_id

# 最近一次全局事件的第一个参数
# 具体含义由 latest_event_id 决定
uint8 latest_event_param_1

# 最近一次全局事件的第二个参数
# 具体含义由 latest_event_id 决定
# 没有第二个参数时为 0
uint8 latest_event_param_2

# 操作手目标：存在性在官方坐标中判定，避免蓝方将无指令(0,0)变成目标。
bool has_operator_target
float32 operator_target_x
float32 operator_target_y
