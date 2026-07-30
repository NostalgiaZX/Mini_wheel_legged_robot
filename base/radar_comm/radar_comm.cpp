/**
 ******************************************************************************
 * @file    radar_comm.cpp/h
 * @brief   Radar interaction data via referee 0x0301. 雷达交互数据(裁判0x0301)
 ******************************************************************************
 * @version V1.0.0
 * @date 2026.07.25
 ******************************************************************************
 * Copyright (c) 2026 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "base/radar_comm/radar_comm.h"

// 解包一帧 0x0301 雷达交互数据到 info_: 先校验发送者为己方雷达、接收者为本机,
// 再按子内容ID(data_cmd_id)分发, 只更新对应字段; 校验失败或非雷达子协议均忽略。
void RadarComm::parse(const robot_interaction_data_t& data,
                      uint16_t self_robot_id) {
  // 裁判系统ID均为十进制(己方ID<100为红方); 己方雷达红方为9, 蓝方为109。
  // 0x0202 告警会分别发给己方英雄和哨兵, 本机只会收到 receiver_id 与自身匹配的一帧。
  const uint16_t own_radar_id = (self_robot_id < 100) ? 9 : 109;
  if (data.sender_id != own_radar_id || data.receiver_id != self_robot_id) {
    return;
  }
  connect_.refresh();
  switch (data.data_cmd_id) {
    case RADAR_ALL_ROBOT_POS_ID: {
      memcpy(&robot_position, data.user_data, sizeof(RobotPosition_t));
      break;
    }
    case RADAR_ENEMY_HP_ID: {
      memcpy(&enemy_robot_hp, data.user_data, sizeof(EnemyRobotHP_t));
      break;
    }
    case RADAR_ALERT_ID: {
      // alert_state bit7: 飞镖/导弹来袭
      alert.missile_alert = (data.user_data[0] & 0x80) != 0;
      break;
    }
    case RADAR_ENEMY_DRONE_ID: {
      // takeoff_state: 0=未起飞, 1=已起飞
      alert.enemy_aerial_alert = data.user_data[0] != 0;
      break;
    }
    case RADAR_SYNC_ID: {
      memcpy(&radar_info, data.user_data, sizeof(RadarInfo_t));
      break;
    }
    case RADAR_ENEMY_BULLET_ID: {
      memcpy(&enemy_robot_bullet, data.user_data,
             sizeof(EnemyRobotBullet_t));
      break;
    }
    case RADAR_ENEMY_TACTICAL_ID: {
      // 0x0206 user_data 20字节, 分散写入已有域:
      // [0-9]  发弹量布局与 EnemyRobotBullet_t 完全一致
      // [10-13] 金币字段与 EnemyCoinRFID_t 前两个 uint16 对齐
      // [14-19] 哨兵模式与五类主要状态
      const uint8_t* p = data.user_data;
      memcpy(&enemy_robot_bullet, p, sizeof(EnemyRobotBullet_t));
      memcpy(&enemy_coin_rfid, p + 10, 2 * sizeof(uint16_t));
      enemy_buff.enemy_sentry_mode            = p[14];
      enemy_buff.enemy_hero_main_status       = p[15];
      enemy_buff.enemy_engineer_main_status   = p[16];
      enemy_buff.enemy_infantry_3_main_status = p[17];
      enemy_buff.enemy_infantry_4_main_status = p[18];
      enemy_buff.enemy_sentry_main_status     = p[19];
      break;
    }
    case RADAR_ENEMY_ECO_RFID_ID: {
      memcpy(&enemy_coin_rfid, data.user_data, sizeof(EnemyCoinRFID_t));
      break;
    }
    case RADAR_ENEMY_BUFF_ID: {
      memcpy(&enemy_buff, data.user_data, sizeof(EnemyBuff_t));
      break;
    }
    default:
      break;
  }
}