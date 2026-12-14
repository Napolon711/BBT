// sentry_ref 业务载荷；字段、顺序及含义以 RefereeSummary.msg 为准。
// 小端、紧凑无填充；bool 在线上使用 uint8_t 0/1，float 使用 IEEE754 binary32。
// 116 个数据字段共 310 字节；EVENT_* 常量不占载荷，不兼容旧 335 字节布局。
#pragma once

#include <cstdint>
#include <limits>

namespace ros2_libxr
{

struct [[gnu::packed]] RefereePackWire
{
  std::uint8_t referee_alive;  // 裁判链路可用性：己方哨兵
  std::uint8_t game_progress;  // 比赛阶段：整场比赛
  std::uint16_t stage_remain_time;  // 当前比赛阶段剩余时间，单位 s
  std::uint8_t robot_level;  // 机器人等级：己方哨兵
  std::uint16_t remain_hp;  // 当前血量：己方哨兵
  std::uint16_t max_hp;  // 最大血量：己方哨兵
  std::uint16_t exchanged_bullet_num;  // 非远程方式兑换得到的 17mm 允许发弹量：己方哨兵
  std::uint16_t exchanged_bullet_times;  // 远程兑换允许发弹量成功次数：己方哨兵
  std::uint16_t exchanged_blood_times;  // 远程兑换血量成功次数：己方哨兵
  std::uint8_t current_state;  // 基础姿态：己方哨兵
  std::uint8_t own_mech_state;  // 己方能量机关当前是否具备进入“正在激活”状态的条件
  std::uint8_t out_of_combat;  // 己方哨兵当前是否处于脱战状态
  std::uint16_t team_allowance_left;  // 己方队伍剩余可兑换的 17mm 允许发弹量
  std::uint8_t posture_strengthened;  // 己方哨兵当前是否处于强化姿态
  std::uint8_t attack_pose_remain_s;  // 己方哨兵进入进攻姿态后，弱化前剩余时间，单位 s
  std::uint8_t defence_pose_remain_s;  // 己方哨兵进入防御姿态后，弱化前剩余时间，单位 s
  std::uint8_t move_pose_remain_s;  // 己方哨兵进入移动姿态后，弱化前剩余时间，单位 s
  std::uint8_t strengthened_attack_remain_s;  // 己方哨兵当前强化进攻姿态剩余时间，单位 s
  std::uint8_t strengthened_defence_remain_s;  // 己方哨兵当前强化防御姿态剩余时间，单位 s
  std::uint8_t strengthened_move_remain_s;  // 己方哨兵当前强化移动姿态剩余时间，单位 s
  std::uint16_t bullet_17_remain;  // 17mm 剩余允许发弹量：己方哨兵
  std::uint16_t ally_base_hp;  // 当前血量：己方基地
  std::uint16_t ally_1_hp;  // 当前血量：己方 1 号重装机器人
  std::uint16_t ally_3_hp;  // 当前血量：己方 3 号步兵机器人
  std::uint16_t ally_4_hp;  // 当前血量：己方 4 号步兵机器人
  std::uint16_t ally_7_hp;  // 当前血量：己方 7 号哨兵机器人
  std::uint16_t enemy_base_hp;  // 当前血量：敌方基地
  std::uint16_t outpost_r_hp;  // 当前血量：场地 R 侧前哨
  std::uint16_t outpost_b_hp;  // 当前血量：场地 B 侧前哨
  std::int16_t damage_difference;  // 己方总伤害减敌方总伤害
  std::uint16_t remaining_gold_coin;  // 剩余金币：己方
  std::uint16_t ally_control_degree;  // 累计控制度：己方
  std::uint16_t enemy_control_degree;  // 累计控制度：敌方
  std::uint8_t supply_zone_active;  // 己方补给区是否激活
  std::uint8_t small_energy_state;  // 己方小能量机关状态
  std::uint8_t big_energy_state;  // 己方大能量机关状态
  std::uint8_t fortress_r_state;  // R 侧堡垒增益点状态，以己方视角解释
  std::uint8_t fortress_b_state;  // B 侧堡垒增益点状态，以己方视角解释
  std::uint8_t base_gain_r_state;  // R 侧基地增益点状态，以己方视角解释
  std::uint8_t base_gain_b_state;  // B 侧基地增益点状态，以己方视角解释
  std::uint8_t own_highland_gain;  // 己方制高点增益点是否激活
  std::uint8_t central_highland_r_state;  // R 侧中央高地增益点状态，以己方视角解释
  std::uint8_t central_highland_b_state;  // B 侧中央高地增益点状态，以己方视角解释
  std::uint8_t outpost_gain_r_state;  // R 侧前哨增益点状态，以己方视角解释
  std::uint8_t outpost_gain_b_state;  // B 侧前哨增益点状态，以己方视角解释
  std::uint8_t outpost_r_control;  // R 侧前哨当前控制状态，以己方视角解释
  std::uint8_t outpost_b_control;  // B 侧前哨当前控制状态，以己方视角解释
  std::uint8_t base_r_control;  // R 侧基地当前控制状态，以己方视角解释
  std::uint8_t base_b_control;  // B 侧基地当前控制状态，以己方视角解释
  float heavy_x;  // 位置 x：己方 1 号重装机器人
  float heavy_y;  // 位置 y：己方 1 号重装机器人
  float standard_3_x;  // 位置 x：己方 3 号步兵机器人
  float standard_3_y;  // 位置 y：己方 3 号步兵机器人
  float standard_4_x;  // 位置 x：己方 4 号步兵机器人
  float standard_4_y;  // 位置 y：己方 4 号步兵机器人
  float map_target_x;  // 操作手指定的目标点 x：发送给己方哨兵
  float map_target_y;  // 操作手指定的目标点 y：发送给己方哨兵
  float enemy_x[4];  // 敌方 1、3、4、7 号机器人 x 坐标
  float enemy_y[4];  // 敌方 1、3、4、7 号机器人 y 坐标
  std::uint16_t enemy_hp[4];  // 敌方 1、3、4、7 号机器人当前血量
  std::uint16_t enemy_bullet_17_remain[4];  // 敌方 1、3、4、7 号机器人剩余 17mm 允许发弹量
  std::uint8_t enemy_healing_buff[4];  // 敌方 1、3、4、7 号机器人回血增益
  std::uint16_t enemy_cooling_buff[4];  // 敌方 1、3、4、7 号机器人射击热量冷却增益
  std::uint8_t enemy_defence_buff[4];  // 敌方 1、3、4、7 号机器人防御增益百分比
  std::uint8_t enemy_neg_defence[4];  // 敌方 1、3、4、7 号机器人负防御增益百分比
  std::uint16_t enemy_attack_buff[4];  // 敌方 1、3、4、7 号机器人攻击增益百分比
  std::uint8_t enemy_major_status[4];  // 敌方 1、3、4、7 号机器人主要状态
  std::uint8_t enemy_sentry_posture;  // 敌方哨兵当前姿态
  std::uint16_t enemy_coins_remaining;  // 敌方剩余金币
  std::uint16_t enemy_coins_cumulative;  // 敌方累计获得金币
  std::uint32_t total_damage_ally;  // 累计总伤害：己方
  std::uint32_t total_damage_enemy;  // 累计总伤害：敌方
  std::int32_t ally_1_bullet_remaining;  // 己方 1 号重装机器人剩余累计允许发弹量
  std::int32_t ally_3_bullet_remaining;  // 己方 3 号步兵机器人剩余累计允许发弹量
  std::int32_t ally_4_bullet_remaining;  // 己方 4 号步兵机器人剩余累计允许发弹量
  std::uint8_t ally_base_status;  // 己方基地防御状态
  std::uint8_t ally_base_shield;  // 己方基地阵地控制状态
  std::uint8_t enemy_base_status;  // 敌方基地防御状态
  std::uint8_t enemy_base_shield;  // 敌方基地阵地控制状态
  std::uint8_t ally_fortress_mechanism_active;  // 己方堡垒正在被敌方激活
  std::int32_t ally_fortress_mechanism_time;  // 己方堡垒被敌方激活的计时，单位 s
  std::uint8_t enemy_fortress_mechanism_active;  // 敌方堡垒正在被己方激活
  std::int32_t enemy_fortress_mechanism_time;  // 敌方堡垒被己方激活的计时，单位 s
  std::uint8_t outpost_r_mechanism_active;  // R 侧前哨阵地特殊机制是否正在生效
  std::int32_t outpost_r_mechanism_time;  // R 侧前哨阵地激活计时
  std::uint8_t outpost_b_mechanism_active;  // B 侧前哨阵地特殊机制是否正在生效
  std::int32_t outpost_b_mechanism_time;  // B 侧前哨阵地激活计时
  std::uint8_t r_mechanism_active;  // R 侧基地阵地特殊机制是否正在生效
  std::int32_t r_mechanism_time;  // R 侧基地阵地激活计时
  std::uint8_t b_mechanism_active;  // B 侧基地阵地特殊机制是否正在生效
  std::int32_t b_mechanism_time;  // B 侧基地阵地激活计时
  std::uint32_t injury_total_damage;  // 己方哨兵本次存活期间受到的累计总伤害
  std::uint16_t injury_killer_robot_id;  // 击杀己方哨兵的机器人编号
  std::uint32_t out_of_combat_countdown;  // 己方哨兵脱战状态倒计时
  std::uint8_t can_remote_heal;  // 己方哨兵当前是否允许远程补血
  std::uint8_t can_remote_ammo;  // 己方哨兵当前是否允许远程补弹
  std::uint16_t buff_robot_id;  // Buff 所属机器人编号
  std::uint8_t buff_type;  // Buff 类型
  std::int32_t buff_level;  // Buff 增益值
  std::uint32_t buff_max_time;  // 这种 Buff 的最大持续时间
  std::uint32_t buff_left_time;  // 这种 Buff 当前剩余时间
  std::uint32_t tech_core_max_difficulty;  // 己方当前可选择的最高科技核心装配难度
  std::uint32_t tech_core_basic_state;  // 己方科技核心基础状态
  std::uint32_t tech_core_putin_state;  // 己方能量单元放入状态
  std::uint32_t tech_core_move_state;  // 己方能量单元平移状态
  std::uint32_t tech_core_rotate_state;  // 己方能量单元旋转状态
  std::uint32_t enemy_tech_core_status;  // 敌方科技核心状态
  std::uint32_t tech_core_remain_time_all;  // 己方四级装配总剩余时间
  std::uint32_t tech_core_remain_time_step;  // 己方当前单个装配步骤的剩余时间
  std::uint8_t latest_event_id;  // 最近一次全局事件类型
  std::uint8_t latest_event_param_1;  // 最近一次全局事件的第一个参数
  std::uint8_t latest_event_param_2;  // 最近一次全局事件的第二个参数
  std::uint16_t self_17mm_barrel_heat;  // 己方 17mm 枪管当前热量
  std::uint16_t self_shooter_barrel_heat_limit;  // 己方枪管热量上限
  std::uint16_t self_shooter_barrel_cooling_value;  // 己方枪管基础冷却率
  std::uint16_t self_cooling_buff;  // 己方当前射击热量冷却增益
};

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "sentry_ref requires IEEE754 binary32");
static_assert(sizeof(RefereePackWire) == 310, "sentry_ref payload layout changed");

// 上行哨兵指令：一话题一字段，字段原样打包
using SentryBulletNumWire = std::uint16_t;        // sentry_buy_bullet_num
using SentryBulletTimesWire = std::uint16_t;       // sentry_remote_buy_bullet_times
using SentryHpTimesWire = std::uint16_t;           // sentry_remote_buy_hp_times
using SentryStateWire = std::uint8_t;             // sentry_state
using FoldCmdWire = std::uint8_t;                 // fold_cmd 0/1/2
using FoldStateWire = std::uint8_t;               // fold_state 0..4

}  // namespace ros2_libxr
