/**
 ******************************************************************************
 * @file    motor_monitor.cpp/h
 * @brief   Motor management. 电机统一管理(DJI 3508轮电机)
 ******************************************************************************
 */

#include "app/motor_monitor.h"

#include <cmath>

#include "base/common/math.h"

// 3508 + C620 力矩输出模型: torque(N*m) -> C620控制量[-16384,16384]
// 3508转子转矩系数0.3/19.2, C620线性映射系数16384/20
float TorqueToC620Intensity(const Motor& motor, const float& torque,
                            const float& speed) {
  (void)speed;
  return math::limitAbs(torque * 52428.8f / fabs(motor.ratio_), 16384);
}

// 电机停转速度上限(dps)
const float motor_stop_rotate_speed_thres = 1200;

// DJI 3508 + C620电调轮电机, 挂载在CAN1
// 控制方式: TORQUE, 由TorqueToC620Intensity把targetTorque换算为C620控制量,
// 与其他轮电机共用CAN1 0x200控制帧; 启用卡尔曼滤波(默认参数),
// 保留kfSpeed()诊断，策略和速度PD用realSpeed()读取C620转速(要求Motor::handle按1ms周期调用)。
// 3508直驱无减速箱: ratio绝对值=1, 符号=轮子安装正方向(1或-1);
// 符号同时归一化力矩输出与轮速反馈方向。手拨该轮向车头滚动, 若realSpeed()为负
// 则把该轮ratio符号取反。
// 当前实车电调ID: CAN1 ID1=左轮, ID3=右轮; 若更换电调ID请调整下面数组槽位。
Motor wheel_l(Motor::M3508, 1.0f, Motor::TORQUE, PID(), PID(), true,
              TorqueToC620Intensity);
Motor wheel_r(Motor::M3508, -1.0f, Motor::TORQUE, PID(), PID(), true,
              TorqueToC620Intensity);
Motor* can1_dji_motor[11] = {
    &wheel_l,  // id:1
    nullptr,  // id:2
    &wheel_r,   // id:3
    nullptr,   // id:4
    nullptr,   // id:5
    nullptr,   // id:6
    nullptr,   // id:7
    nullptr,   // id:8
    nullptr,   // id:9
    nullptr,   // id:10
    nullptr,   // id:11
};
Motor* can2_dji_motor[11] = {
    nullptr,  // id:1
    nullptr,  // id:2
    nullptr,  // id:3
    nullptr,  // id:4
    nullptr,  // id:5
    nullptr,  // id:6
    nullptr,  // id:7
    nullptr,  // id:8
    nullptr,  // id:9
    nullptr,  // id:10
    nullptr,  // id:11
};

DJIMotorDriver dji_motor_driver(can1_dji_motor, can2_dji_motor);

MotorConnection motor_connection;

// Stop and shut off all motors
// 所有电机先停转再断电
void allMotorsStopShutoff(void) {
  for (int i = 0; i < 11; i++) {
    if (can1_dji_motor[i] != nullptr &&
        can1_dji_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can1_dji_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can1_dji_motor[i]->mode_ = Motor::STOP;
      } else {
        can1_dji_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
    if (can2_dji_motor[i] != nullptr &&
        can2_dji_motor[i]->mode_ != Motor::INIT) {
      if (fabs(can2_dji_motor[i]->motor_data_.rotate_speed) >
          motor_stop_rotate_speed_thres) {
        can2_dji_motor[i]->mode_ = Motor::STOP;
      } else {
        can2_dji_motor[i]->mode_ = Motor::POWEROFF;
      }
    }
  }
}

// Startup all motors
// 所有电机启动
void allMotorsOn(void) {
  for (int i = 0; i < 11; i++) {
    if (can1_dji_motor[i] != nullptr &&
        can1_dji_motor[i]->mode_ != Motor::INIT) {
      can1_dji_motor[i]->mode_ = Motor::WORKING;
    }
    if (can2_dji_motor[i] != nullptr &&
        can2_dji_motor[i]->mode_ != Motor::INIT) {
      can2_dji_motor[i]->mode_ = Motor::WORKING;
    }
  }
}

// Reset all motors.
// 电机统一初始化
void allMotorsInit(void) {
  dji_motor_driver.idConfig();
  for (int i = 0; i < 11; i++) {
    if (can1_dji_motor[i] != nullptr) {
      can1_dji_motor[i]->reset();
    }
    if (can2_dji_motor[i] != nullptr) {
      can2_dji_motor[i]->reset();
    }
  }
}

// Handle all motors. Called in motorTask
// 电机统一处理，在motorTask中调用
void allMotorsHandle(void) {
  for (int i = 0; i < 11; i++) {
    if (can1_dji_motor[i] != nullptr) {
      can1_dji_motor[i]->handle();
    }
    if (can2_dji_motor[i] != nullptr) {
      can2_dji_motor[i]->handle();
    }
  }
  allMotorsConnection();
}

// Check CAN channel and id of received CAN message
// 校验接收信息的CAN通道和ID，调用对应回调函数
void motorsCanRxMsgHandle(CAN_HandleTypeDef* hcan,
                          CAN_RxHeaderTypeDef rx_header, uint8_t* rx_data) {
  if (dji_motor_driver.canRxMsgCheck(hcan, rx_header)) {
    dji_motor_driver.canRxMsgCallback(hcan, rx_header, rx_data);
  }
}

void allMotorsConnection() {
  motor_connection.raw = 0;
  motor_connection.bits.wheel_l = wheel_l.connect_.check();
  motor_connection.bits.wheel_r = wheel_r.connect_.check();
}
