/**
******************************************************************************
 * @file    dm_motor_driver.cpp/h
 * @brief   DM motor driver(DM8009). DM电机驱动
 * @author  shj_available
 * @note
 *
 ******************************************************************************
 */

#ifndef DM_MOTOR_DRIVER_H
#define DM_MOTOR_DRIVER_H

#include "can.h"
#include "hardware_config.h"
#include "base/motor/motor.h"

namespace dmmotor {

typedef enum CANIDRange {
  ID_1_4,
  ID_5_8,
} CANIDRange_e;

typedef enum CANRxError {
  NO_ERROR,
  ID_OUTRANGE,
  MOTOR_UNDEFINED,
  TYPE_MISMATCH,
} CANRxError_e;

// 电调反馈数据
typedef struct RawData {
  int16_t ecd;               // encoder value(0~8191) 编码器值(0~8191)
  int16_t rotate_speed_rpm;  // rotational speed*100(rpm) 转速*100(单位rpm)
  int16_t torq_current;      // torque current(mA） 转矩电流(单位mA)
  int8_t temp;               // temperature 温度(℃)
} RawData_t;

};  // namespace dm_motor
#endif //DM_MOTOR_DRIVER_H

// DM motor driver class
// 达妙电机驱动封装
class DMMotorDriver {
public:
  DMMotorDriver(Motor* can1_motor[8], Motor* can2_motor[8]) {
    memcpy(can1_motor_, can1_motor, 8 * sizeof(Motor*));
    memcpy(can2_motor_, can2_motor, 8 * sizeof(Motor*));
  }

  // Configure motor id.
  // 配置电机id
  void idConfig(void);

  // Transmit control value package. Called in canTask.
  // 控制量打包发送，在CANTask中和其他CAN通信函数统一管理调用
  void canTxMsg(uint8_t can_channel, dmmotor::CANIDRange_e id_range);

  // Check CAN channel and CAN message header id
  // 校验CAN通道和ID
  bool canRxMsgCheck(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header);

  // Receive feedback data message callback. Called in
  // HAL_CAN_RxFifo0MsgPendingCallback()
  // 电调反馈信息接受回调，在HAL_CAN_RxFifo0MsgPendingCallback中调用
  void canRxMsgCallback(CAN_HandleTypeDef* hcan, CAN_RxHeaderTypeDef rx_header,
                        uint8_t rx_data[8]);

private:
  // Motor pointer group
  Motor* can1_motor_[8];
  Motor* can2_motor_[8];

  // transmit
  CAN_HandleTypeDef* hcan_;
  CAN_TxHeaderTypeDef can_tx_header_;
  uint8_t can_tx_data_[8];
  uint32_t can_tx_mail_box_;
  uint32_t motor_id_base_;

  // receive
  uint32_t motor_id_;
  dmmotor::RawData_t can1_raw_data_[11];  // 原始数据
  dmmotor::RawData_t can2_raw_data_[11];  // 原始数据
  dmmotor::CANRxError_e error_state_;
};