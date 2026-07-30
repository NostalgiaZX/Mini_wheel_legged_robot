/**
 ******************************************************************************
 * @file    cv_protocol.h
 * @brief   CV-control communication protocol. 视觉-电控通信协议
 * @author  Spoon Guan
 ******************************************************************************
 * @protocol 通信协议
 * 1. UART config 串口配置
 *    波特率115200，8位数据位，1位停止位，无硬件流控，无校验位
 * 2. frame format 数据帧格式
 *    header(3-byte)+data(n-byte)+tail(2-byte)
 *    header: SOF(1-byte, 0x23)+pack_id(1-byte)+data_len(1-byte,=n)
 *    data: n-byte
 *    tail: CRC16(2-byte)
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef CV_PROTOCOL_H
#define CV_PROTOCOL_H

#include <stdint.h>
#include <string.h>

#ifndef __packed
#define __packed __attribute__((packed))
#endif

// CV工作模式
enum class CVMode : uint8_t {
  // mode: IDLE
  // CV工作线程: io
  // 通信包
  // CV->board: GENERAL
  // board->CV: GENERAL
  IDLE = 0x00,

  // mode: AUTOAIM(自瞄)
  // CV工作线程: io, autoaim
  // 通信包
  // CV->board: GENERAL, AIM_SHOOT
  // board->CV: GENERAL, AIM_SHOOT
  AUTOAIM = 0x01,

  // mode: ENERGY(能量机关)
  // CV工作线程: io, energy
  // 通信包
  // CV->board: GENERAL, AIM_SHOOT
  // board->CV: GENERAL, AIM_SHOOT
  ENERGY = 0x02,

  // mode: ENERGY_DISTURB(反符)
  // CV工作线程: io, energy
  // 通信包
  // CV->board: GENERAL, AIM_SHOOT
  // board->CV: GENERAL, AIM_SHOOT
  ENERGY_DISTURB = 0x03,

  // mode: NAVIGATION(导航)
  // CV工作线程: io, navigation
  // 通信包
  // CV->board: GENERAL, NAVIGATION
  // board->CV: GENERAL, NAVIGATION
  NAVIGATION = 0x04,

  // mode: DECISION(决策)
  // CV工作线程: io, autoaim, navigation, decision
  // 通信包
  // CV->board: GENERAL, AUTOAIM, NAVIGATION
  // board->CV: GENERAL, AUTOAIM, NAVIGATION, GAME_STATUS
  DECISION = 0x05,

  // todo: 工程相关
};

#define CV_COMM_MAX_SIZE 64
#define CV_COMM_SOF 0x23  // start of frame

namespace cvcomm {

// Data frame
typedef struct Frame {
  uint8_t sof;
  uint8_t pack_id;
  uint8_t data_len;
  // uint8_t data[n];
  uint16_t crc16;
} Frame_t;

// Pack ID

// 数据传输方向
typedef enum MsgStream {
  PC2BOARD = 0x00,
  BOARD2PC = 0x10,
} MsgStream_e;

// 数据包类别
typedef enum MsgType {
  GENERAL = 0x00,      // 通用(模式切换)数据包
  AIM_SHOOT = 0x01,    // 云台+发射数据包
  NAVIGATION = 0x02,   // NOT USED
  GAME_STATUS = 0x03,  // NOT USED
  DECISION = 0X04,     // NOT USED
  AUX_AUTOAIM = 0X05,  // NOT USED
  CUSTOM_CLIENT = 0x06,// 自定义客户端数据包
  // todo: 工程相关(机械臂等)
} MsgType_e;

// general通用数据包----------------------------------------------------------------
namespace general {
// 通用数据包(视觉->电控) id-0x00
typedef struct PC2Board {
  uint8_t mode_fdb;  // 视觉工作模式反馈
} __packed PC2Board_t;

// 通用数据包(电控->视觉) id-0x10
typedef struct Board2PC {
  uint8_t mode;  // 视觉工作模式
} __packed Board2PC_t;
}  // namespace general

// aimshoot自瞄(瞄准发射相关)数据包--------------------------------------------------
namespace aimshoot {
// 自瞄数据包(视觉->电控) id-0x01
typedef struct PC2Board {
  // yaw左+右-，pitch下+上-(ZYX欧拉角，右手定则)
  float yaw_angle;     // deg
  float pitch_angle;   // deg
  float yaw_speed;     // dps
  float pitch_speed;   // dps
  float dist;          // m，视觉测量距离
  uint8_t shoot_flag;  // 发射标志
  uint32_t shoot_id;   // 发射id
  uint8_t enemy_id;    // 敌方id
} __packed PC2Board_t;

// 自瞄数据包(电控->视觉) id-0x11
typedef struct Board2PC {
  // yaw左+右-，pitch下+上-(ZYX欧拉角，右手定则)
  uint8_t self_id;        // 用于判断红蓝方
  float yaw_angle;        // deg
  float pitch_angle;      // deg
  float yaw_speed;        // dps
  float pitch_speed;      // dps
  float yaw_offset;       // deg，电控yaw补偿
  float pitch_offset;     // deg，电控pitch补偿
  float shoot_speed;      // m/s，射速
  uint8_t shoot_delay;    // ms 发射延迟
  uint32_t shoot_id_fdb;  // 发射id反馈(=对应的shoot_id)
  uint8_t is_big_energy;  // 0-小符，1-大符
  float pos_x;            // UWB / 选手端小地图点击位置（反符用）
  float pos_y;            // UWB / 选手端小地图点击位置（反符用）
  uint8_t right_mouse_click;
} __packed Board2PC_t;
}  // namespace aimshoot

// navigation导航数据包-------------------------------------------------------
namespace navigation {
// 导航数据包(视觉->电控) id-0x02
typedef struct PC2Board {
  // 底盘速度指令
  float vx;  // m/s，底盘前后速度，前+后-
  float vy;  // m/s，底盘左右速度，左+右-
  float wz;  // dps，底盘旋转角速度，逆时针+顺时针-
} __packed PC2Board_t;

// 导航数据包(电控->视觉) id-0x12
typedef struct Board2PC {
  // 里程计(世界坐标系)
  float x;      // m
  float y;      // m
  float theta;  // deg
} __packed Board2PC_t;
}  // namespace navigation

// game Statusb比赛信息数据包--------------------------------------------------
namespace gamestatus {
// 比赛信息数据包(视觉->电控) id-0x03
typedef struct GameStatus_PC2Board {
  uint8_t reserve;
} __packed PC2Board_t;

// 比赛信息数据包(电控->视觉) id-0x13
typedef struct GameStatusMsg_Board2PC {
  uint8_t robot_id;
  uint8_t remain_HP;
  uint8_t max_HP;
  // 全体机器人血量
  struct GameRobotHP {
    uint16_t red_1_robot_HP;
    uint16_t red_2_robot_HP;
    uint16_t red_3_robot_HP;
    uint16_t red_4_robot_HP;
    uint16_t red_5_robot_HP;
    uint16_t red_7_robot_HP;
    uint16_t red_outpost_HP;
    uint16_t red_base_HP;
    uint16_t blue_1_robot_HP;
    uint16_t blue_2_robot_HP;
    uint16_t blue_3_robot_HP;
    uint16_t blue_4_robot_HP;
    uint16_t blue_5_robot_HP;
    uint16_t blue_7_robot_HP;
    uint16_t blue_outpost_HP;
    uint16_t blue_base_HP;
  } __packed game_robot_hp;
  // 场地事件数据
  // bit 0-2：
  // bit 0：己方补给站 1号补血点占领状态 1为已占领；
  // bit 1：己方补给站 2号补血点占领状态 1为已占领；
  // bit 2：己方补给站 3号补血点占领状态 1为已占领；
  // bit 3-5：己方能量机关状态：
  // • bit 3为打击点占领状态，1为占领；
  // • bit 4为小能量机关激活状态，1为已激活；
  // • bit 5为大能量机关激活状态，1为已激活；
  // bit 6：己方侧R2/B2环形高地占领状态1为已占领；
  // bit 7：己方侧R3/B3梯形高地占领状态 1为已占领；
  // bit 8：己方侧R4/B4梯形高地占领状态 1为已占领；
  // bit 9：己方基地护盾状态：
  // • 1为基地有虚拟护盾血量；
  // • 0为基地无虚拟护盾血量；
  // bit 10：己方前哨战状态：
  // • 1为前哨战存活；
  // • 0为前哨战被击毁；
  // bit 10-31: 保留
  uint32_t event_data;
  struct GameRobotPos {
    float x;
    float y;
    float z;
    float yaw;
  } __packed game_robot_pos;
} __packed Board2PC_t;
}  // namespace gamestatus


namespace custom_client {
// 自定义客户端数据包(电控->视觉) id-0x16
// TODO: 测试、确定协议，目前包体为 23Byte
typedef struct CustomClientMsg_Board2PC {
  uint16_t cap_voltage;                 // 超电电压，单位mV
  uint8_t velocity_max;                 // 底盘速度上限，单位 m/s （该值/10为真值）
  int8_t barrel_angle;                  // 图传相对底盘+x方向角度, [-180, 180]deg （该值x2为真值）
  struct {
    uint8_t left_distance;              // 左tof测距，最大值5000,单位mm（该值x20为真值）
    uint8_t right_distance;             // 右tof， 同上（该值x20为真值）
    uint8_t center_distance;            // 滤波计算中心距离，用于跳跃判断（该值x20为真值）
    uint8_t velocity;                   // 底盘线速度（该值/10为真值）
  }__packed jump_data;
  struct {
    uint8_t length_l;                   // 左腿长度 （cm）
    uint8_t phi_l;                      // 左腿大腿与髋关节的夹角 （deg）（该值x2为真值）
    uint8_t theta_l;                    // 左轮与髋关节的夹角 （deg）（该值x2为真值）
    uint8_t length_r;                   // 右腿长度 （cm）
    uint8_t phi_r;                      // 右腿大腿与髋关节的夹角 （deg）（该值x2为真值）
    uint8_t theta_r;                    // 右轮与髋关节的夹角 （deg）（该值x2为真值）
  } __packed leg_data;
  struct {
    uint8_t autoaim_mode: 2;            // 自瞄工作线程： 0-Aim， 1-Energy， 2-Anti
    uint8_t status: 2;                  // 自瞄状态： 0-CV_OFF, 1-IDLE, 2-AIM, 3-SHOOT
  } __packed autoaim_data;
  struct {
    /* ----------机器人异常情况----------- */
    bool fric_l_offline: 1;
    bool fric_r_offline: 1;
    bool stir_offline: 1;
    bool ultra_cap_offline: 1;
    bool cv_offline: 1;
    bool hip_l_offline: 1;
    bool hip_r_offline: 1;
    bool knee_l_offline: 1;
    bool knee_r_offline: 1;
    bool wheel_l_offline: 1;
    bool wheel_r_offline: 1;
    bool gmy_offline: 1;
    bool gmp_offline: 1;
    bool stir_block: 1;
    bool stir_over_temp: 1;
    /* ----------对局关键事件----------- */
    bool enemy_hero_instant_revive: 1;          // 敌方英雄买活
    bool enemy_hero_in_base: 1;                 // 敌方英雄冲家
    bool base_under_attack: 1;                  // 基地遭到攻击
    bool fortress_occupied: 1;                  // 堡垒正被占领
    bool video_cutoff: 1;                       // 图传黄牌切断
    /* -------------跳跃目标------------- */
    bool jump_target: 1;                        // 0-SLOPE, 1-DOUBLE STEP
    bool can_jump: 1;                           // 0-未进入跳跃档位， 1-Jump Ready
  }__packed warnings;
  struct {
    uint8_t enemy_hero_bullet;                  // 敌方英雄允许发弹量 (0-100), 255为不可用
    uint8_t enemy_infantry3_bullet;             // 敌方3号步兵允许发弹量 (0-250, 此值乘3为真值), 255为不可用
    uint8_t enemy_infantry4_bullet;             // 敌方4号步兵允许发弹量 (0-250, 此值乘3为真值), 255为不可用
    uint8_t enemy_aerial_bullet;                // 敌方飞机允许发弹量 (0-250, 此值乘3为真值), 255为不可用
    uint8_t enemy_sentry_bullet;                // 敌方哨兵允许发弹量 (0-250, 此值乘3为真值), 255为不可用
  } __packed enemy_projectile_allowance;
  uint16_t enemy_coin_remain;                   // 敌方剩余金币
  uint16_t enemy_total_coin;                    // 敌方总金币
  struct {
    // bit 0-2: 敌方哨兵姿态： 1-进攻 2-防御 3-移动 4-强化进攻 5-强化防御 6-强化移动
    uint8_t enemy_sentry_posture: 3;
    // bit 3-4: 敌方英雄主要状态： 0-存活 1-战亡 2-无敌但不虚弱 3-无敌且虚弱 （下同）
    uint8_t enemy_hero_status: 2;
    // bit 5-6: 敌方工程主要状态
    uint8_t enemy_engineer_status: 2;
    // bit 7-8: 敌方3号步兵主要状态
    uint8_t enemy_infantry3_status: 2;
    // bit 9-10: 敌方4号步兵主要状态
    uint8_t enemy_infantry4_status: 2;
    // bit 11-12: 敌方哨兵主要状态
    uint8_t enemy_sentry_status: 2;
    // bit 13：雷达数据帧是否有效  1-数据帧有效，0-无效
    uint8_t radar_data_valid: 1;
    // bit 14-15: 保留位
    uint8_t reserved: 2;
  } __packed enemy_robot_status;
  
} __packed Board2PC_t;
}

}  // namespace cvcomm

#endif  // CV_PROTOCOL_H