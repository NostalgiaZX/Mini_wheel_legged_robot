/**
 ******************************************************************************
 * @file    radar_comm.cpp/h
 * @brief   Radar interaction data via referee 0x0301. 雷达交互数据(裁判0x0301)
 ******************************************************************************
 * @version V1.0.0
 * @date 2026.07.25
 * @note
 * 己方雷达通过裁判系统 0x0301 机器人交互数据, 用不同的子内容ID(data_cmd_id)向
 * 哨兵同步多种战场信息, 每帧只携带一个子协议。本模块负责按 data_cmd_id 分发解包,
 * 各字段布局详见 radar_protocol/doc/referee_protocol/0x0301。多字节字段均为小端, 与 STM32 本地
 * 字节序一致, 故可直接按 packed 结构拷贝。
 ******************************************************************************
 * Copyright (c) 2026 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef RADAR_COMM_H
#define RADAR_COMM_H

#include "base/common/connect.h"
#include "base/referee_comm/referee_protocol.h"

// 0x0301 雷达 -> 己方 子内容ID (data_cmd_id)
typedef enum RadarInteractionSubID {
  RADAR_ALL_ROBOT_POS_ID = 0x0200,   // 全车坐标                      --哨兵接收
  RADAR_ENEMY_HP_ID = 0x0201,        // 敌方血量                      --哨兵接收
  RADAR_ALERT_ID = 0x0202,           // 飞镖告警                      --哨兵接收             
  RADAR_ENEMY_DRONE_ID = 0x0203,     // 无人机告警                    --哨兵接收
  RADAR_SYNC_ID = 0x0204,            // 雷达标记 & 易伤状态            --哨兵接收
  RADAR_ENEMY_BULLET_ID = 0x0205,    // 敌方允许发弹量                 --哨兵接收
  RADAR_ENEMY_TACTICAL_ID = 0x0206,  // 敌方金币、发弹量、主要状态       --英雄、步兵、飞机接收
  RADAR_ENEMY_ECO_RFID_ID = 0x0207,  // 敌方金币与RFID状态             --哨兵接收
  RADAR_ENEMY_BUFF_ID = 0x0208,      // 敌方增益、哨兵模式与主要状态      --哨兵接收
} RadarInteractionSubID_e;

// 0x0200 全车坐标, 12 辆车 x/y, 均为 uint16 小端, 单位 cm (user_data 48 字节)
struct RobotPosition_t {
  uint16_t enemy_hero_x = 0, enemy_hero_y = 0;              // 敌方英雄
  uint16_t enemy_engineer_x = 0, enemy_engineer_y = 0;      // 敌方工程
  uint16_t enemy_infantry_3_x = 0, enemy_infantry_3_y = 0;  // 敌方3号步兵
  uint16_t enemy_infantry_4_x = 0, enemy_infantry_4_y = 0;  // 敌方4号步兵
  uint16_t enemy_aerial_x = 0, enemy_aerial_y = 0;          // 敌方空中
  uint16_t enemy_sentry_x = 0, enemy_sentry_y = 0;          // 敌方哨兵
  uint16_t ally_hero_x = 0, ally_hero_y = 0;                // 己方英雄
  uint16_t ally_engineer_x = 0, ally_engineer_y = 0;        // 己方工程
  uint16_t ally_infantry_3_x = 0, ally_infantry_3_y = 0;    // 己方3号步兵
  uint16_t ally_infantry_4_x = 0, ally_infantry_4_y = 0;    // 己方4号步兵
  uint16_t ally_aerial_x = 0, ally_aerial_y = 0;            // 己方空中
  uint16_t ally_sentry_x = 0, ally_sentry_y = 0;            // 己方哨兵
} __packed;

// 0x0201 敌方血量, 均为 uint16 小端 (user_data 12 字节)
struct EnemyRobotHP_t {
  uint16_t enemy_hero_hp = 0xFFFF;        // 敌方英雄
  uint16_t enemy_engineer_hp = 0xFFFF;    // 敌方工程
  uint16_t enemy_infantry_3_hp = 0xFFFF;  // 敌方3号步兵
  uint16_t enemy_infantry_4_hp = 0xFFFF;  // 敌方4号步兵
  uint16_t reserved = 0;             // 保留位(原样透传)
  uint16_t enemy_sentry_hp = 0xFFFF;      // 敌方哨兵
} __packed;

// 0x0202 + 0x0203 告警, 解包为布尔量
struct Alert_t {
  bool missile_alert = false;       // 0x0202 alert_state bit7: 飞镖/导弹来袭告警
  bool enemy_aerial_alert = false;  // 0x0203 takeoff_state: 敌方无人机已起飞
};

// 0x0204 雷达标记状态 & 双倍易伤情况
struct mark_progress_t {
  bool enemy_hero_vulnerable: 1;          // 敌方英雄是否被标记易伤
  bool enemy_engineer_vulnerable: 1;      // 敌方工程是否被标记易伤
  bool enemy_infantry3_vulnerable: 1;     // 敌方3号步兵是否被标记易伤
  bool enemy_infantry4_vulnerable: 1;     // 敌方4号步兵是否被标记易伤
  bool enemy_aerial_special_mark: 1;      // 敌方飞机是否被标记
  bool enemy_sentry_vulnerable: 1;        // 敌方哨兵是否被标记易伤
  bool ally_hero_special_mark: 1;         // 己方英雄是否被标记
  bool ally_engineer_special_mark: 1;     // 己方工程是否被标记
  bool ally_infantry3_special_mark: 1;    // 己方3号步兵是否被标记
  bool ally_infantry4_special_mark: 1;    // 己方4号步兵是否被标记
  bool ally_aerial_special_mark: 1;       // 己方飞机是否被标记
  bool ally_sentry_special_mark: 1;       // 己方哨兵是否被标记
  bool enemy_aerial_targeted_by_ally_radar: 1;  // 敌方飞机正被反制中
  bool enemy_aerial_countered: 1;               // 敌方飞机已被反制
  bool ally_aerial_targeted_by_enemy_radar: 1;  // 己方飞机正被反制中
  bool ally_aerial_countered: 1;                // 己方飞机已被反制
} __packed;

struct radar_status_t {
  uint8_t remain_double_penetration: 2;       // 剩余双倍易伤次数
  bool enemy_in_double_penetration: 1;        // 敌方是否处于双倍易伤
  uint8_t enemy_decrypt_level: 2;             // 敌方干扰波等级
  uint8_t reserved: 3;
} __packed;

struct RadarInfo_t {
  mark_progress_t mark_progress{};
  radar_status_t radar_status{};
} __packed;

// 0x0205 敌方允许发弹量, 均为 uint16 小端 (user_data 10 字节)
struct EnemyRobotBullet_t {
  uint16_t enemy_hero_allowance = 0xFFFF;        // 敌方英雄
  uint16_t enemy_infantry_3_allowance = 0xFFFF;  // 敌方3号步兵
  uint16_t enemy_infantry_4_allowance = 0xFFFF;  // 敌方4号步兵
  uint16_t enemy_aerial_allowance = 0xFFFF;      // 敌方空中单位
  uint16_t enemy_sentry_allowance = 0xFFFF;      // 敌方哨兵
} __packed;

// 0x0207 敌方金币与 RFID 状态, 小端 (user_data 8 字节)
struct EnemyCoinRFID_t {
  uint16_t enemy_remaining_gold_coin = 0xFFFF;  // 敌方剩余金币
  uint16_t enemy_total_gold_coin = 0xFFFF;      // 敌方累计金币
  uint32_t enemy_rfid_status = 0xFFFF;          // 敌方 RFID/占点状态(原样透传, 不拆位)
} __packed;

// 0x0208 单车增益块, 7 字节, cooling/attack 为 uint16 小端
struct BuffStatus_t {
  uint8_t recovery_buff = 0;       // 回血增益
  uint16_t cooling_buff = 0;       // 冷却增益
  uint8_t defence_buff = 0;        // 防御增益
  uint8_t vulnerability_buff = 0;  // 负防御(易伤)增益
  uint16_t attack_buff = 0;        // 攻击增益
} __packed;

// 0x0208 敌方增益、哨兵模式与主要状态 (user_data 41 字节)
struct EnemyBuff_t {
  BuffStatus_t enemy_hero_buff{};         // 敌方英雄
  BuffStatus_t enemy_engineer_buff{};     // 敌方工程
  BuffStatus_t enemy_infantry_3_buff{};   // 敌方3号步兵
  BuffStatus_t enemy_infantry_4_buff{};   // 敌方4号步兵
  BuffStatus_t enemy_sentry_buff{};       // 敌方哨兵
  uint8_t enemy_sentry_mode = 0;            // 敌方哨兵当前模式
  uint8_t enemy_hero_main_status = 0;       // 敌方英雄主要状态
  uint8_t enemy_engineer_main_status = 0;   // 敌方工程主要状态
  uint8_t enemy_infantry_3_main_status = 0; // 敌方3号步兵主要状态
  uint8_t enemy_infantry_4_main_status = 0; // 敌方4号步兵主要状态
  uint8_t enemy_sentry_main_status = 0;     // 敌方哨兵主要状态
} __packed;


// Radar communication class 雷达交互数据解包类
// 接收裁判系统 0x0301 机器人交互数据帧(由 RefereeComm 转发), 按子内容ID解包累积。
class RadarComm {
 public:
  // 解包一帧 0x0301 雷达交互数据(data)并累积到 info_。self_robot_id 为本机裁判
  // 系统ID(robot_status_.robot_id), 用于校验发送者为己方雷达、接收者为本机。
  // 每帧仅含一个子协议, 按 data_cmd_id 分发, 只更新对应字段; 其余忽略。
  void parse(const robot_interaction_data_t& data, uint16_t self_robot_id);

  Connect connect_{1000};

  RobotPosition_t robot_position;         // 0x0200 全车坐标
  EnemyRobotHP_t enemy_robot_hp;          // 0x0201 敌方血量
  Alert_t alert;                          // 0x0202/0x0203 告警
  RadarInfo_t radar_info;                 // 0x0204 雷达标记状态 & 双倍易伤情况
  EnemyRobotBullet_t enemy_robot_bullet;  // 0x0205/0x0206 敌方允许发弹量
  EnemyCoinRFID_t enemy_coin_rfid;        // 0x0206/0x0207 敌方金币与RFID
  EnemyBuff_t enemy_buff;                 // 0x0206/0x0208 敌方增益与状态
};

#endif  // RADAR_COMM_H