/**
 ******************************************************************************
 * @file    g431_motor_driver.cpp/h
 * @brief   G431 FOC driver board motor driver. G431 FOC驱动板电机驱动
 * @note
 * CAN协议(小端, 原始float32, 无字节序转换, 参见G431工程 User/CAN_App.c):
 *   TX(本板发给电机板) StdId 0x101, 8字节:
 *     [0:4) float 电机1(CAN_MOTOR_ID=1)目标转速(RPM, 转子机械转速)
 *     [4:8) float 电机2(CAN_MOTOR_ID=2)目标转速(RPM, 转子机械转速)
 *     轮速闭环在电机板内完成(7.CloseLoop-Speed)
 *   RX(电机板反馈) StdId 0x200+id(id=1/2), 8字节:
 *     [0:4) float 编码器连续位置(多圈累加, rad)
 *     [4:8) float 编码器速度(rad/s)
 * 两块电机板共用一帧控制报文(0x101)，分别用各自反馈帧ID(0x201/0x202)区分。
 ******************************************************************************
 */

#ifndef G431_MOTOR_DRIVER_H
#define G431_MOTOR_DRIVER_H

#include <string.h>

#include "can.h"
#include "hardware_config.h"

#include "base/motor/motor.h"

namespace g431motor {

typedef enum CANRxError {
  NO_ERROR,
  ID_OUTRANGE,
  MOTOR_UNDEFINED,
} CANRxError_e;

// 电机板反馈原始数据
typedef struct RawData {
  float position_rad;  // 多圈累加编码器位置(rad)
  float speed_radps;   // 编码器速度(rad/s)
} RawData_t;

};  // namespace g431motor

// G431 FOC驱动板电机驱动类
class G431MotorDriver {
 public:
  G431MotorDriver(Motor* can1_motor[2], Motor* can2_motor[2]) {
    memcpy(can1_motor_, can1_motor, 2 * sizeof(Motor*));
    memcpy(can2_motor_, can2_motor, 2 * sizeof(Motor*));
  }

  // Configure motor id(1/2, 对应电机板CAN_MOTOR_ID).
  // 配置电机id
  void idConfig(void);

  // Transmit control value package(两电机目标转速打包进同一帧0x101). Called in canTask.
  // 控制量打包发送，在CANTask中和其他CAN通信函数统一管理调用
  void canTxMsg(uint8_t can_channel);

  // Check CAN channel and CAN message header id
  // 校验CAN通道和ID
  bool canRxMsgCheck(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header);

  // Receive feedback data message callback. Called in
  // HAL_CAN_RxFifo0MsgPendingCallback()
  // 电机板反馈信息接收回调，在HAL_CAN_RxFifo0MsgPendingCallback中调用
  void canRxMsgCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                        uint8_t rx_data[8]);

 private:
  // Motor pointer group(id1, id2)
  Motor* can1_motor_[2];
  Motor* can2_motor_[2];

  // transmit
  CAN_HandleTypeDef* hcan_;
  CAN_TxHeaderTypeDef can_tx_header_;
  uint8_t can_tx_data_[8];  // 0x101
  uint32_t can_tx_mail_box_;

  // receive
  g431motor::RawData_t can1_raw_data_[2];  // 原始数据
  g431motor::RawData_t can2_raw_data_[2];  // 原始数据
  g431motor::CANRxError_e error_state_;
};

#endif  // G431_MOTOR_DRIVER_H
