#include "bbt_decide/referee_executor.hpp"

#include <cmath>

namespace bbt_decide
{

RefereeExecutor::State RefereeExecutor::project_state(const Summary& summary) const
{
  State state;
  state.referee_alive = summary.referee_alive;
  state.game_progress = summary.game_progress;
  state.stage_remain_time = summary.stage_remain_time;
  state.robot_level = summary.robot_level;
  state.remain_hp = summary.remain_hp;
  state.max_hp = summary.max_hp;
  state.exchanged_bullet_num = summary.exchanged_bullet_num;
  state.exchanged_bullet_times = summary.exchanged_bullet_times;
  state.exchanged_blood_times = summary.exchanged_blood_times;
  state.current_state = summary.current_state;
  state.own_mech_state = summary.own_mech_state;
  state.out_of_combat = summary.out_of_combat;
  state.team_allowance_left = summary.team_allowance_left;
  state.posture_strengthened = summary.posture_strengthened;
  state.attack_pose_remain_s = summary.attack_pose_remain_s;
  state.defence_pose_remain_s = summary.defence_pose_remain_s;
  state.move_pose_remain_s = summary.move_pose_remain_s;
  state.strengthened_attack_remain_s = summary.strengthened_attack_remain_s;
  state.strengthened_defence_remain_s = summary.strengthened_defence_remain_s;
  state.strengthened_move_remain_s = summary.strengthened_move_remain_s;
  state.bullet_17_remain = summary.bullet_17_remain;
  state.self_17mm_barrel_heat = summary.self_17mm_barrel_heat;
  state.self_shooter_barrel_heat_limit = summary.self_shooter_barrel_heat_limit;
  state.self_shooter_barrel_cooling_value = summary.self_shooter_barrel_cooling_value;
  state.self_cooling_buff = summary.self_cooling_buff;
  state.ally_base_hp = summary.ally_base_hp;
  state.ally_1_hp = summary.ally_1_hp;
  state.ally_3_hp = summary.ally_3_hp;
  state.ally_4_hp = summary.ally_4_hp;
  state.ally_7_hp = summary.ally_7_hp;
  state.enemy_base_hp = summary.enemy_base_hp;
  state.outpost_own_hp = own_blue_ ? summary.outpost_b_hp : summary.outpost_r_hp;
  state.outpost_enemy_hp = own_blue_ ? summary.outpost_r_hp : summary.outpost_b_hp;
  state.damage_difference = summary.damage_difference;
  state.remaining_gold_coin = summary.remaining_gold_coin;
  state.ally_control_degree = summary.ally_control_degree;
  state.enemy_control_degree = summary.enemy_control_degree;
  state.supply_zone_active = summary.supply_zone_active;
  state.small_energy_state = summary.small_energy_state;
  state.big_energy_state = summary.big_energy_state;
  state.fortress_own_state = own_blue_ ? summary.fortress_b_state : summary.fortress_r_state;
  state.fortress_enemy_state = own_blue_ ? summary.fortress_r_state : summary.fortress_b_state;
  state.base_gain_own_state = own_blue_ ? summary.base_gain_b_state : summary.base_gain_r_state;
  state.base_gain_enemy_state = own_blue_ ? summary.base_gain_r_state : summary.base_gain_b_state;
  state.own_highland_gain = summary.own_highland_gain;
  state.central_highland_own_state =
      own_blue_ ? summary.central_highland_b_state : summary.central_highland_r_state;
  state.central_highland_enemy_state =
      own_blue_ ? summary.central_highland_r_state : summary.central_highland_b_state;
  state.outpost_gain_own_state =
      own_blue_ ? summary.outpost_gain_b_state : summary.outpost_gain_r_state;
  state.outpost_gain_enemy_state =
      own_blue_ ? summary.outpost_gain_r_state : summary.outpost_gain_b_state;
  state.outpost_own_control = own_blue_ ? summary.outpost_b_control : summary.outpost_r_control;
  state.outpost_enemy_control = own_blue_ ? summary.outpost_r_control : summary.outpost_b_control;
  state.base_own_control = own_blue_ ? summary.base_b_control : summary.base_r_control;
  state.base_enemy_control = own_blue_ ? summary.base_r_control : summary.base_b_control;
  state.heavy_x = summary.heavy_x;
  state.heavy_y = summary.heavy_y;
  state.standard_3_x = summary.standard_3_x;
  state.standard_3_y = summary.standard_3_y;
  state.standard_4_x = summary.standard_4_x;
  state.standard_4_y = summary.standard_4_y;
  state.enemy_x = summary.enemy_x;
  state.enemy_y = summary.enemy_y;
  state.enemy_hp = summary.enemy_hp;
  state.enemy_bullet_17_remain = summary.enemy_bullet_17_remain;
  state.enemy_healing_buff = summary.enemy_healing_buff;
  state.enemy_cooling_buff = summary.enemy_cooling_buff;
  state.enemy_defence_buff = summary.enemy_defence_buff;
  state.enemy_neg_defence = summary.enemy_neg_defence;
  state.enemy_attack_buff = summary.enemy_attack_buff;
  state.enemy_major_status = summary.enemy_major_status;
  state.enemy_sentry_posture = summary.enemy_sentry_posture;
  state.enemy_coins_remaining = summary.enemy_coins_remaining;
  state.enemy_coins_cumulative = summary.enemy_coins_cumulative;
  state.total_damage_ally = summary.total_damage_ally;
  state.total_damage_enemy = summary.total_damage_enemy;
  state.ally_1_bullet_remaining = summary.ally_1_bullet_remaining;
  state.ally_3_bullet_remaining = summary.ally_3_bullet_remaining;
  state.ally_4_bullet_remaining = summary.ally_4_bullet_remaining;
  state.ally_base_status = summary.ally_base_status;
  state.ally_base_shield = summary.ally_base_shield;
  state.enemy_base_status = summary.enemy_base_status;
  state.enemy_base_shield = summary.enemy_base_shield;
  state.ally_fortress_mechanism_active = summary.ally_fortress_mechanism_active;
  state.ally_fortress_mechanism_time = summary.ally_fortress_mechanism_time;
  state.enemy_fortress_mechanism_active = summary.enemy_fortress_mechanism_active;
  state.enemy_fortress_mechanism_time = summary.enemy_fortress_mechanism_time;
  state.outpost_own_mechanism_active =
      own_blue_ ? summary.outpost_b_mechanism_active : summary.outpost_r_mechanism_active;
  state.outpost_own_mechanism_time =
      own_blue_ ? summary.outpost_b_mechanism_time : summary.outpost_r_mechanism_time;
  state.outpost_enemy_mechanism_active =
      own_blue_ ? summary.outpost_r_mechanism_active : summary.outpost_b_mechanism_active;
  state.outpost_enemy_mechanism_time =
      own_blue_ ? summary.outpost_r_mechanism_time : summary.outpost_b_mechanism_time;
  state.own_mechanism_active =
      own_blue_ ? summary.b_mechanism_active : summary.r_mechanism_active;
  state.own_mechanism_time = own_blue_ ? summary.b_mechanism_time : summary.r_mechanism_time;
  state.enemy_mechanism_active =
      own_blue_ ? summary.r_mechanism_active : summary.b_mechanism_active;
  state.enemy_mechanism_time = own_blue_ ? summary.r_mechanism_time : summary.b_mechanism_time;
  state.injury_total_damage = summary.injury_total_damage;
  state.injury_killer_robot_id = summary.injury_killer_robot_id;
  state.out_of_combat_countdown = summary.out_of_combat_countdown;
  state.can_remote_heal = summary.can_remote_heal;
  state.can_remote_ammo = summary.can_remote_ammo;
  state.buff_robot_id = summary.buff_robot_id;
  state.buff_type = summary.buff_type;
  state.buff_level = summary.buff_level;
  state.buff_max_time = summary.buff_max_time;
  state.buff_left_time = summary.buff_left_time;
  state.tech_core_max_difficulty = summary.tech_core_max_difficulty;
  state.tech_core_basic_state = summary.tech_core_basic_state;
  state.tech_core_putin_state = summary.tech_core_putin_state;
  state.tech_core_move_state = summary.tech_core_move_state;
  state.tech_core_rotate_state = summary.tech_core_rotate_state;
  state.enemy_tech_core_status = summary.enemy_tech_core_status;
  state.tech_core_remain_time_all = summary.tech_core_remain_time_all;
  state.tech_core_remain_time_step = summary.tech_core_remain_time_step;
  state.latest_event_id = summary.latest_event_id;
  state.latest_event_param_1 = summary.latest_event_param_1;
  state.latest_event_param_2 = summary.latest_event_param_2;

  const bool flip_coords = enable_red_blue_cal_ && own_blue_;
  if (flip_coords)
  {
    state.heavy_x = 28.0f - state.heavy_x;
    state.heavy_y = 15.0f - state.heavy_y;
    state.standard_3_x = 28.0f - state.standard_3_x;
    state.standard_3_y = 15.0f - state.standard_3_y;
    state.standard_4_x = 28.0f - state.standard_4_x;
    state.standard_4_y = 15.0f - state.standard_4_y;
    for (size_t i = 0; i < state.enemy_x.size(); ++i)
    {
      state.enemy_x[i] = 28.0f - state.enemy_x[i];
      state.enemy_y[i] = 15.0f - state.enemy_y[i];
    }
  }

  // 在任何红蓝变换之前按原始官方坐标 (0,0) 与有限性判定是否存在操作手目标
  const bool op_finite =
      std::isfinite(summary.map_target_x) && std::isfinite(summary.map_target_y);
  state.has_operator_target =
      op_finite && (summary.map_target_x != 0.0f || summary.map_target_y != 0.0f);
  if (state.has_operator_target)
  {
    state.operator_target_x = flip_coords ? 28.0f - summary.map_target_x : summary.map_target_x;
    state.operator_target_y = flip_coords ? 15.0f - summary.map_target_y : summary.map_target_y;
  }
  return state;
}

}  // namespace bbt_decide
