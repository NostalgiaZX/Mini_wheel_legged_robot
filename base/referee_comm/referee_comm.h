/**
 ******************************************************************************
 * @file    referee_comm.cpp/h
 * @brief   Referee communication(UART). 裁判系统通信(UART)
 ******************************************************************************
 * @version V1.2.0
 * @date 2026.02.09
 * @protocol
 * 1. UART config 串口配置
 *    常规链路: 波特率115200，8位数据位，1位停止位，无硬件流控，无校验位
 *    图传链路: 波特率921600，8位数据位，1位停止位，无硬件流控，无校验位
 * 2. frame format 数据帧格式
 *    header(5-byte) + cmd_id(2-byte) + data(n-byte) + tail(2-byte, CRC16)
 *    header: SOF(1-byte, 0xA5) + data_len(2-byte) + seq(1-byte) + CRC8(1-byte)
 *    data: n-byte
 *    tail: CRC16(2-byte, 整包校验)
 ******************************************************************************
 * Copyright (c) 2026 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef REFEREE_COMM_H
#define REFEREE_COMM_H

#include "base/common/connect.h"
#include "base/common/fifo_buffer.h"
#include "base/referee_comm/referee_protocol.h"
#include "usart.h"

#define REFEREE_TX_BUF_SIZE REFEREE_COMM_FRAME_MAX_SIZE
#define REFEREE_RX_BUF_SIZE REFEREE_COMM_FRAME_MAX_SIZE

// Referee communication class 裁判系统通信类
class RefereeComm {
 public:
  RefereeComm(UART_HandleTypeDef* huart = nullptr);

  // Init UART receive 初始化，打开UART接收
  void init(void);
  // Handle data, check connection 处理数据，检查连接状态
  void handle(void);

  // // Data transmit 数据发送
  void txMsg(void);

  // Data receive callback 接收中断
  void rxCallback(void);
  // UART端口校验
  bool uartCheck(UART_HandleTypeDef* huart) { return huart == huart_; }

  UART_HandleTypeDef* getHuart() const;

 public:
  Connect connect_;

  game_status_t game_status_;      // 比赛状态数据
  game_result_t game_result_;      // 比赛结果数据
  game_robot_HP_t game_robot_HP_;  // 机器人血量数据
  game_enemy_HP_t game_enemy_HP_={999,99,99,999,999,999,999,9999};
  event_data_t event_data_;            // 场地事件数据
  referee_warning_t referee_warning_;  // 裁判警告数据
  dart_info_t dart_info_;              // 飞镖发射相关数据

  robot_status_t robot_status_;  // 机器人性能体系数据
  power_heat_data_t power_heat_data_;  // 实时底盘缓冲能量和射击热量数据
  robot_pos_t robot_pos_;              // 机器人位置数据
  buff_t buff_;                        // 机器人增益和底盘能量数据
  hurt_data_t hurt_data_;              // 伤害状态数据
  shoot_data_t shoot_data_;            // 实时射击数据
  projectile_allowance_t projectile_allowance_;  // 允许发弹量
  rfid_status_t rfid_status_;                    // 机器人RFID模块状态
  dart_client_cmd_t dart_client_cmd_;            // 飞镖选手端指令数据
  ground_robot_position_t ground_robot_position_;  // 地面机器人位置数据
  radar_mark_data_t radar_mark_data_;              // 雷达标记进度数据
  sentry_info_t sentry_info_;  // 哨兵自主决策信息同步
  radar_info_t radar_info_;    // 雷达自主决策信息同步
  robot_interaction_data_t robot_interaction_data_;  // 机器人交互数据
  custom_robot_data_t custom_robot_data_;  // 自定义控制器交互数据(另外实现)

  map_command_t map_command_;              // 选手端小地图交互数据
  uint32_t map_command_receive_tick_ = 0;

  map_robot_data_t map_robot_data_;  // 选手端小地图接收雷达数据
  custom_client_data_t custom_client_data_;  // 自定义控制器与选手端交互数据
  map_data_t map_data_;        // 选手端小地图接收路径数据
  custom_info_t custom_info_;  // 选手端小地图接收机器人数据
  robot_custom_data_t robot_custom_data_;  // 自定义控制器接收机器人数据
  robot_custom_data_2_t robot_custom_data_2_;  // 机器人发送给自定义客户端的数据
  robot_custom_data_3_t robot_custom_data_3_;  // 自定义客户端发送给机器人的自定义指令

 private:
  UART_HandleTypeDef* huart_;

  struct Tx_t {
    uint8_t buf[REFEREE_TX_BUF_SIZE];
    RefereeCommFrame_t frame;
    uint32_t pack_size;
  } tx_;

  struct Rx_t {
    Rx_t(void) : fifo(buf, REFEREE_RX_BUF_SIZE) {}

    uint8_t byte[1];
    uint8_t buf[REFEREE_RX_BUF_SIZE];
    FIFOBuffer fifo;
    RefereeCommFrame_t frame;
    uint32_t expect_size;
  } rx_;

  enum MessageUnpackStep_e {
    WAIT,
    DATA_LEN,
    SEQ,
    HEADER_CRC8,
    CMD_ID,
    DATA,
    PACK_CRC16,
    READ_DATA,
  } unpack_step_;

  enum UnpackError_e {
    NO_ERROR,
    DATA_LEN_OUTRANGE,
    HEADER_CRC_FAIL,
    ID_UNDEFINED,
    PACK_CRC_FAIL,
  } unpack_error_;
};

#endif  // REFEREE_COMM_H