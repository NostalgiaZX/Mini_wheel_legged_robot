//
// Created by 流苏 on 2026/5/28.
#include "base/custom_comm/custom_comm.h"
#include "app/gimbal.h"
#include "app/motor_monitor.h"
#include "app/shoot.h"
#include "app/wheel_legged_chassis.h"
#include "base/cv_comm/cv_comm.h"
#include "base/radar_comm/radar_comm.h"

extern RefereeComm referee;
extern CVComm cv_comm;
extern CapComm ultra_cap;
extern WheelLeggedChassis chassis;
extern Gimbal gimbal;
extern Shoot shoot;
extern RadarComm radar_comm;

const uint32_t custom_timeout = 100;

CustomComm::CustomComm(CAN_HandleTypeDef* hcan)
    : connect_(custom_timeout), hcan_(hcan) {}

// Check CAN channel and id of received CAN message
// 校验接收信息的 CAN 通道和 ID
bool CustomComm::canRxMsgCheck(CAN_HandleTypeDef* hcan,
                               CAN_RxHeaderTypeDef rx_header) {
  return hcan == hcan_ && rx_header.StdId == custom_id_;
}

// 13-bit signed mouse_z/8 -> int16 mouse_z
int16_t CustomComm::unpackMouseZ(uint16_t packed_z_button) {
  int16_t mouse_z_div8 = packed_z_button & 0x1FFF;

  // 13-bit 符号扩展
  if (mouse_z_div8 & 0x1000) {
    mouse_z_div8 |= 0xE000;
  }

  return mouse_z_div8 * 8;
}

// Receive feedback data message callback. Called in
// HAL_CAN_RxFifo0MsgPendingCallback()
// 自定义客户端键鼠信息接收回调，在 HAL_CAN_RxFifo0MsgPendingCallback 中调用
void CustomComm::canRxMsgCallback(CAN_HandleTypeDef* hcan,
                                  CAN_RxHeaderTypeDef rx_header,
                                  uint8_t rx_data[8]) {
  rx_msg_.mouse_x = static_cast<int16_t>(
      static_cast<uint16_t>(rx_data[0]) |
      (static_cast<uint16_t>(rx_data[1]) << 8));

  rx_msg_.mouse_y = static_cast<int16_t>(
      static_cast<uint16_t>(rx_data[2]) |
      (static_cast<uint16_t>(rx_data[3]) << 8));

  uint16_t packed_z_button =
      static_cast<uint16_t>(rx_data[4]) |
      (static_cast<uint16_t>(rx_data[5]) << 8);

  rx_msg_.mouse_z = unpackMouseZ(packed_z_button);

  rx_msg_.mouse_l = packed_z_button & (1u << 13);
  rx_msg_.mouse_r = packed_z_button & (1u << 14);
  rx_msg_.mouse_m = packed_z_button & (1u << 15);

  rx_msg_.key = static_cast<uint16_t>(rx_data[6]) |
                (static_cast<uint16_t>(rx_data[7]) << 8);

  connect_.refresh();
  has_new_data_ = true;
}

// 同步自定义客户端UI数据 (Refresh at 10Hz)
void CustomComm::SyncUIData() {
  if (HAL_GetTick() - last_tick > 100) {
    auto&& tx_msg = cv_comm.custom_client_board2pc_msg_;
    tx_msg.cap_voltage = static_cast<uint16_t>(ultra_cap.cap_voltage_ * 1000);
    tx_msg.velocity_max = static_cast<uint8_t>(
        chassis.KinematicLimit().velocity_max * 10);
    // tx_msg.projectile_allowance = static_cast<int16_t>(
    //     referee.projectile_allowance_.projectile_allowance_17mm);
    tx_msg.barrel_angle = static_cast<int8_t>(
       math::degNormalize180(GMY.motor_data_.angle) / 2.f);
    
    tx_msg.jump_data.left_distance = static_cast<uint16_t>(math::limitMax(
      chassis.tof_data_.left_dis * 1000, 5000) / 20.f);
    tx_msg.jump_data.right_distance = static_cast<uint16_t>(math::limitMax(
      chassis.tof_data_.right_dis * 1000, 5000) / 20.f);
    tx_msg.jump_data.center_distance = static_cast<uint16_t>(math::limitMax(
      chassis.tof_data_.center_dis * 1000, 5000) / 20.f);
    tx_msg.jump_data.velocity = static_cast<uint8_t>(chassis.x().s_dot * 10);
    
    tx_msg.leg_data.length_l = static_cast<uint8_t>(chassis.l().l_l * 100);
    tx_msg.leg_data.length_r = static_cast<uint8_t>(chassis.l().l_r * 100);
    float phi_2_l = chassis.l().phi_2_l;
    float theta_l = chassis.x().theta_ll;
    float phi_2_r = chassis.l().phi_2_r;
    float theta_r = chassis.x().theta_lr;
    // 为防止数值溢出，需要限制原始角度在(-180, 180)范围内
    tx_msg.leg_data.theta_l = static_cast<int8_t>(
      math::rad2deg(math::radNormalizePI(theta_l - 0.5f * PI)) / 2);
    tx_msg.leg_data.theta_r = static_cast<int8_t>(
      math::rad2deg(math::radNormalizePI(theta_r - 0.5f * PI)) / 2);
    tx_msg.leg_data.phi_l = static_cast<int8_t>(
      math::rad2deg(math::radNormalizePI(theta_l - phi_2_l - 0.5f * PI)) / 2);
    tx_msg.leg_data.phi_r = static_cast<int8_t>(
      math::rad2deg(math::radNormalizePI(theta_r - phi_2_r - 0.5f * PI)) / 2);
    
    if (cv_comm.mode_ == CVMode::ENERGY) {
      tx_msg.autoaim_data.autoaim_mode = 1;
    } else if (cv_comm.mode_ == CVMode::ENERGY_DISTURB) {
      tx_msg.autoaim_data.autoaim_mode = 2;
    } else {
      tx_msg.autoaim_data.autoaim_mode = 0;
    }
    if (!cv_comm.aim_shoot_connect_.check()) {
      tx_msg.autoaim_data.status = 0;
    } else if (cv_comm.aim_shoot_pc2board_msg_.shoot_flag == 2) {
      tx_msg.autoaim_data.status = 1;
    } else if (cv_comm.aim_shoot_pc2board_msg_.shoot_flag == 0) {
      tx_msg.autoaim_data.status = 2;
    } else {
      tx_msg.autoaim_data.status = 3;
    }
    // 机器人电控异常
    static bool last_is_alive = false;
    static uint32_t revive_tick = 0;
    bool is_alive = referee.robot_status_.current_HP > 0;
    if (is_alive && !last_is_alive) {
      revive_tick = HAL_GetTick();
    }
    last_is_alive = is_alive;
    bool is_alive_5s = is_alive && HAL_GetTick() - revive_tick > 5000;
    tx_msg.warnings.fric_l_offline = !FRICL.connect_.check() && is_alive_5s;
    tx_msg.warnings.fric_r_offline = !FRICR.connect_.check() && is_alive_5s;
    tx_msg.warnings.stir_offline = !STIR.connect_.check() && is_alive_5s;
    tx_msg.warnings.ultra_cap_offline = !ultra_cap.connect_.check() && is_alive_5s;
    tx_msg.warnings.cv_offline = !cv_comm.aim_shoot_connect_.check();
    tx_msg.warnings.hip_l_offline = !hip_l.connect_.check() && is_alive_5s;
    tx_msg.warnings.hip_r_offline = !hip_r.connect_.check() && is_alive_5s;
    tx_msg.warnings.knee_l_offline = !knee_l.connect_.check() && is_alive_5s;
    tx_msg.warnings.knee_r_offline = !knee_r.connect_.check() && is_alive_5s;
    tx_msg.warnings.wheel_l_offline = !wheel_l.connect_.check() && is_alive_5s;
    tx_msg.warnings.wheel_r_offline = !wheel_r.connect_.check() && is_alive_5s;
    tx_msg.warnings.gmy_offline = !GMY.connect_.check() && is_alive_5s;
    tx_msg.warnings.gmp_offline = !GMP.connect_.check() && is_alive_5s;
    tx_msg.warnings.stir_block = HAL_GetTick() - shoot.GetBlockTick() < 3000 && shoot.GetBlockTick() != 0;
    tx_msg.warnings.stir_over_temp = STIR.motor_data_.temp > 99;
    // TODO: Enemy HP
    tx_msg.warnings.enemy_hero_instant_revive = false;
    // 敌方英雄是否在己方基地里
    const bool is_self_on_red = referee.robot_status_.robot_id < 100;
    bool enemy_hero_in_base = false;
    if (referee.map_robot_data_.opponent_hero_position_x == 0 &&
        referee.map_robot_data_.opponent_hero_position_y == 0) {
      enemy_hero_in_base = false;
        } else if ((is_self_on_red &&
          referee.map_robot_data_.opponent_hero_position_x < 1400 - 600) ||
          (!is_self_on_red && referee.map_robot_data_.opponent_hero_position_x > 1400 + 600)) {
          enemy_hero_in_base = true;
          }
    tx_msg.warnings.enemy_hero_in_base = enemy_hero_in_base;
    // 己方基地是否被攻击
    static uint16_t base_hp = 5000;
    static uint16_t base_last_hp = 5000;
    static uint32_t base_attacked_tick = 0;
    base_last_hp = base_hp;
    base_hp = referee.game_robot_HP_.ally_base_HP;
    bool base_attacked = base_last_hp > base_hp;  // 血量减少
    if (base_attacked) {
      base_attacked_tick = HAL_GetTick();
    }
    if (HAL_GetTick() - base_attacked_tick < 3000) {
      tx_msg.warnings.base_under_attack = true;
    } else {
      tx_msg.warnings.base_under_attack = false;
    }
    // 己方堡垒正被占领
    tx_msg.warnings.fortress_occupied = (referee.event_data_.event_data >> 25 & 0x03) == 2;
    // TODO: 测试
    // 黄牌判断
    static uint32_t video_cut_end_tick = 0;
    static referee_warning_t referee_last_warning = referee.referee_warning_;
    // 数据改变 -> 己方受到判罚
    if (memcmp(&referee_last_warning, &referee.referee_warning_, sizeof(referee_last_warning)) != 0) {
      // 双方黄牌 或 己方非当前机器人黄牌 -> 遮挡2s
      // 己方当前机器人黄牌 -> 遮挡5s
      uint16_t cutoff_duration;
      if (referee.referee_warning_.offending_robot_id == referee.robot_status_.robot_id) {
        cutoff_duration = 5000;
      } else {
        cutoff_duration = 2000;
      }
      // 遮挡时间可叠加
      if (HAL_GetTick() > video_cut_end_tick) {
        video_cut_end_tick = HAL_GetTick() + cutoff_duration;
      } else {
        video_cut_end_tick += cutoff_duration;
      }
    }
    referee_last_warning = referee.referee_warning_;
    tx_msg.warnings.video_cutoff = (HAL_GetTick() < video_cut_end_tick);

    // 跳跃目标
    if (chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::SLOPE) {
      tx_msg.warnings.jump_target = 0;
    } else {
      tx_msg.warnings.jump_target = 1;
    }
    // 跳跃开启
    tx_msg.warnings.can_jump = chassis.GetChassisState() ==
                        WheelLeggedChassis::ChassisMode::JUMP_READY && !chassis.tof_data_.reset_flag;

    // 将雷达解析信息波数据转发给自定义客户端
    tx_msg.enemy_projectile_allowance.enemy_hero_bullet =
      math::limit(radar_comm.enemy_robot_bullet.enemy_hero_allowance, 0, 255);
    tx_msg.enemy_projectile_allowance.enemy_infantry3_bullet =
      math::limit(radar_comm.enemy_robot_bullet.enemy_infantry_3_allowance / 3.f, 0, 255);
    tx_msg.enemy_projectile_allowance.enemy_infantry4_bullet =
      math::limit(radar_comm.enemy_robot_bullet.enemy_infantry_4_allowance / 3.f, 0, 255);
    tx_msg.enemy_projectile_allowance.enemy_aerial_bullet =
      math::limit(radar_comm.enemy_robot_bullet.enemy_aerial_allowance / 3.f, 0, 255);
    tx_msg.enemy_projectile_allowance.enemy_sentry_bullet =
      math::limit(radar_comm.enemy_robot_bullet.enemy_sentry_allowance / 3.f, 0, 255);

    tx_msg.enemy_coin_remain = radar_comm.enemy_coin_rfid.enemy_remaining_gold_coin;
    tx_msg.enemy_total_coin = radar_comm.enemy_coin_rfid.enemy_total_gold_coin;
    tx_msg.enemy_robot_status.enemy_sentry_posture = radar_comm.enemy_buff.enemy_sentry_mode;
    tx_msg.enemy_robot_status.enemy_hero_status = radar_comm.enemy_buff.enemy_hero_main_status;
    tx_msg.enemy_robot_status.enemy_engineer_status = radar_comm.enemy_buff.enemy_engineer_main_status;
    tx_msg.enemy_robot_status.enemy_infantry3_status = radar_comm.enemy_buff.enemy_infantry_3_main_status;
    tx_msg.enemy_robot_status.enemy_infantry4_status = radar_comm.enemy_buff.enemy_infantry_4_main_status;
    tx_msg.enemy_robot_status.enemy_sentry_status = radar_comm.enemy_buff.enemy_sentry_main_status;
    tx_msg.enemy_robot_status.radar_data_valid = radar_comm.connect_.check();
    

    last_tick = HAL_GetTick();
  }
}