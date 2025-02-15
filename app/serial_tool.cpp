/**
 ******************************************************************************
 * @file    serial_tool.cpp/h
 * @brief   Serial tool message package. 串口工具(Serial tool)debug信息封装
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/serial_tool.h"
#include <stdio.h>
#include "app/gimbal.h"
#include "app/imu_monitor.h"
#include "app/wheel_legged_chassis.h"
#include "base/referee_comm/referee_comm.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceFS;
extern WheelLeggedChassis chassis;
extern IMU board_imu;
extern RefereeComm referee;
extern Gimbal gimbal;

// 数据发送封装，在robot.cpp中调用
void SerialStudio::handle(void) {
#ifdef DEBUG_USB
  // USB auto reconnect in suspended state
  // USB挂起状态下重新初始化自动重连
  if (hUsbDeviceFS.dev_state == USBD_STATE_SUSPENDED) {
    if (HAL_GetTick() - usb_init_tick > 100) {
      MX_USB_DEVICE_Init();
      usb_init_tick = HAL_GetTick();
    }
  }
#endif  // DEBUG_USB
  txRecoveryData();
}

// USB接收回调
void SerialStudio::usbRxCallback(uint8_t* buf, uint32_t len) {
  rx_.len = MIN(len, sizeof(rx_.buf));
  memcpy(rx_.buf, buf, rx_.len);
}

// UART接收回调
void SerialStudio::uartRxCallback(void) {
  // todo
}

// 数据打包发送
void SerialStudio::txData(float* data, uint16_t data_len) {
  // SerialPlot message transmit
  // Data Format:
  // ASCII, Column Delimiter: comma, Filter by Prefix: Disabled
  tx_.len = 0;
  for (int i = 0; i < data_len; i++) {
    if (i != data_len - 1)
      tx_.len += sprintf((char*)tx_.buf + tx_.len, "%.3f,", data[i]);
    else
      tx_.len += sprintf((char*)tx_.buf + tx_.len, "%.3f\n", data[i]);
  }

#ifdef DEBUG_USB
  CDC_Transmit_FS((uint8_t*)tx_.buf, tx_.len);
#endif  // DEBUG_USB
  if (huart_ != nullptr) {
    HAL_UART_Transmit_IT(huart_, (uint8_t*)tx_.buf, tx_.len);
  }
}

// 平衡底盘数据可视化/采集
void SerialStudio::txChassisData() {
  sys_time_ = (float)HAL_GetTick() * 1e-3f;
  float txdata_pack[] = {sys_time_,
                         chassis.x().s,
                         chassis.x_d().s,
                         chassis.x().s_dot,
                         chassis.x_d().s_dot,
                         chassis.x().phi,
                         chassis.x_d().phi,
                         chassis.x().phi_dot,
                         chassis.x_d().phi_dot,
                         chassis.x().theta_ll,
                         chassis.x().theta_ll_dot,
                         chassis.x().theta_lr,
                         chassis.x().theta_lr_dot,
                         chassis.x().theta_b,
                         chassis.x().theta_b_dot,
                         chassis.t().hip_left,
                         chassis.t().hip_right,
                         chassis.t().knee_left,
                         chassis.t().knee_right,
                         chassis.t().wheel_left,
                         chassis.t().wheel_right,
                         chassis.l().l_l,
                         chassis.l().l_r,
                         chassis.l().psi};
  txData(txdata_pack, sizeof(txdata_pack) / sizeof(float));
}

void SerialStudio::txSupportForceData() {
  sys_time_ = (float)HAL_GetTick() * 1e-3f;
  float txdata_pack[] = {sys_time_,
                         chassis.F_N_l(),
                         chassis.F_N_r(),
                         chassis.l().l_l,
                         chassis.l().l_r,
                         chassis.l().l_l_dot,
                         chassis.l().l_r_dot,
                         chassis.l().l_l_ddot,
                         chassis.l().l_r_ddot,
                         chassis.t().hip_left,
                         chassis.t().knee_left,
                         hip_l.motor_data_.current,
                         knee_l.motor_data_.current,
                         chassis.l().height,
                         chassis.l_d().height};
  txData(txdata_pack, sizeof(txdata_pack) / sizeof(float));
}

void SerialStudio::txSlipData() {
  sys_time_ = (float)HAL_GetTick() * 1e-3f;
  float txdata_pack[] = {sys_time_,
                         chassis.a_x_imu(),
                         chassis.a_x_wheel(),
                         chassis.slip_factor(),
                         chassis.t().wheel_left,
                         chassis.t().wheel_right};
  txData(txdata_pack, sizeof(txdata_pack) / sizeof(float));
}

void SerialStudio::txChassisIMUData() {
  sys_time_ = (float)HAL_GetTick() * 1e-3f;
  float txdata_pack[] = {sys_time_,
                         chassis.x().phi,
                         chassis.x_d().phi,
                         chassis.x().phi_dot,
                         chassis.x_d().phi_dot,
                         board_imu.roll(),
                         board_imu.pitch(),
                         board_imu.yaw(),
                         board_imu.axSensor(),
                         board_imu.aySensor(),
                         board_imu.azSensor(),
                         board_imu.refCenAccelX(),
                         board_imu.refCenAccelY(),
                         board_imu.refCenAccelZ(),
                         board_imu.refOverallAccelNorm(),
                         board_imu.accelNorm(),
                         board_imu.axSensorFiltered(),
                         board_imu.aySensorFiltered(),
                         board_imu.azSensorFiltered()};
  txData(txdata_pack, sizeof(txdata_pack) / sizeof(float));
}

void SerialStudio::txChassisPowerData() {
  sys_time_ = (float)HAL_GetTick() * 1e-3f;
  float txdata_pack[] = {sys_time_,
                         chassis.velocity_max(),
                         chassis.yaw_velocity_max(),
                         chassis.x().s_dot,
                         chassis.x().phi_dot,
                         chassis.power_fdb(),
                         chassis.ref_power_limit(),
                         referee.power_heat_data_.chassis_power,
                         chassis.power_limit_velocity_max(),
                         chassis.power_limit_yaw_velocity_max()};
  txData(txdata_pack, sizeof(txdata_pack) / sizeof(float));
}

void SerialStudio::txRecoveryData() {
  sys_time_ = (float)HAL_GetTick() * 1e-3f;
  float txdata_pack[] = {sys_time_,
                         gimbal.ref_.yaw,
                         gimbal.ref_.pitch,
                         gimbal.fdb_.yaw,
                         gimbal.fdb_.pitch,
                         (float)chassis.GetStartupState(),
                         (float)chassis.GetWorkMode(),
                         chassis.absolute_roll(),
                         chassis.absolute_pitch(),
                         chassis.absolute_yaw(),
                         chassis.absolute_theta_ll(),
                         chassis.absolute_theta_lr(),
                         GMY.motor_data_.angle,
                         GMP.motor_data_.angle};
  txData(txdata_pack, sizeof(txdata_pack) / sizeof(float));
}
