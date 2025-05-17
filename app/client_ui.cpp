//
// Created by oierp on 2024/8/2.
//

#include "client_ui.h"
#include "app/imu_monitor.h"
#include "app/motor_monitor.h"
#include "app/shoot.h"
#include "app/wheel_legged_chassis.h"
#include "base//tof_comm/tof_comm.h"
#include "base/cap_comm/cap_comm.h"
#include "base/common/math.h"
#include "base/cv_comm/cv_comm.h"
#include "base/referee_comm/referee_comm.h"

// UI function prototypes
void DrawCap();
void DrawError();
void DrawMisc();
void DrawDirection();
void DrawJumping();

extern UI ui;
extern CapComm ultra_cap;
extern CVComm cv_comm;
extern WheelLeggedChassis chassis;
extern RefereeComm referee;
extern TOFComm tof_comm;
extern Shoot shoot;

extern bool boost_mode;

UIFunc_t ui_func[]{DrawCap, DrawError, DrawMisc, DrawDirection};

void DrawCap() {
  float cap_energy =
      100.f *
      (powf((float)ultra_cap.rx_msg_.cap_voltage / 1000.0f, 2) - 256.f) / 420.f;
  cap_energy = math::limit(cap_energy, 0.f, 100.f);

  Color color;
  if (!boost_mode || referee.robot_status_.chassis_power_limit < 60) {
    color = PURPLE;
  } else {
    color = GREEN;
  }

  // 34.29%
  // 65.00%

  ui.add((new Rect("rc0", 2, PURPLE, 4, 960 - 200 - 4 / 2, 800 + 4 / 2 + 6 / 2,
                   960 - 200 + 137, 800 - 4 / 2 - 6 / 2))
             ->setPriority(1)
             ->setPriorityCalcFunc(defaultPriRule))
      .add((new Rect("rc1", 2, ORANGE, 4, 960 - 200 + 137, 800 + 4 / 2 + 6 / 2,
                     960 - 200 + 260, 800 - 4 / 2 - 6 / 2))
               ->setPriority(1)
               ->setPriorityCalcFunc(defaultPriRule))
      .add((new Rect("rc2", 0, GREEN, 4, 960 - 200 + 260, 800 + 4 / 2 + 6 / 2,
                     960 + 200 + 4 / 2, 800 - 4 / 2 - 6 / 2))
               ->setPriority(1)
               ->setPriorityCalcFunc(defaultPriRule))
      .add((new Line("lc0", 0, color, 6, 960 - 200, 800,
                     960 - 200 + (int)cap_energy * 4, 800))
               ->setPriority(10)
               ->setPriorityCalcFunc(defaultPriRule));
}

void DrawWarning(bool flag, const char name[3], const char* message,
                 uint8_t& error_count, uint8_t length) {
  uint32_t blink_time = 500;
  uint16_t line_space = 40;
  uint8_t priority = 2;
  if (flag) {
    if (HAL_GetTick() / blink_time % 2) {
      ui.add((new Str(name, 1, BLACK, 20, length, 3, 1500,
                      800 - line_space * error_count, message))
                 ->setPriority(priority)
                 ->setPriorityCalcFunc(defaultPriRule));
    } else {
      ui.add((new Str(name, 1, WHITE, 20, length, 3, 1500,
                      800 - line_space * error_count, message))
                 ->setPriority(priority)
                 ->setPriorityCalcFunc(defaultPriRule));
    }
    error_count++;
  } else {
    ui.del(name);
  }
}

void DrawError() {
  // Check errors
  static bool last_is_alive = false;
  static uint32_t revive_tick = 0;
  bool is_alive = referee.robot_status_.current_HP > 0;
  if (is_alive && !last_is_alive) {
    revive_tick = HAL_GetTick();
  }
  last_is_alive = is_alive;
  bool is_alive_5s = is_alive && HAL_GetTick() - revive_tick > 5000;
  bool projectile_allowance =
      referee.projectile_allowance_.projectile_allowance_17mm > 0;
  bool fric_l_offline = !FRICL.connect_.check() && is_alive_5s;
  bool fric_r_offline = !FRICR.connect_.check() && is_alive_5s;
  bool stir_offline = !STIR.connect_.check() && is_alive_5s;
  bool fric_l_warning = FRICL.connect_.check() &&
                        fabs(FRICL.motor_data_.rotate_speed) < 20000.f &&
                        fabs(FRICL.control_data_.target_speed) > 20000.f;
  bool fric_r_warning = FRICR.connect_.check() &&
                        fabs(FRICR.motor_data_.rotate_speed) < 20000.f &&
                        fabs(FRICR.control_data_.target_speed) > 20000.f;
  bool ultra_cap_offline = !ultra_cap.connect_.check();
  bool cv_offline = !cv_comm.aim_shoot_connect_.check();
  bool hip_l_offline = !hip_l.connect_.check() && is_alive_5s;
  bool hip_r_offline = !hip_r.connect_.check() && is_alive_5s;
  bool knee_l_offline = !knee_l.connect_.check() && is_alive_5s;
  bool knee_r_offline = !knee_r.connect_.check() && is_alive_5s;
  bool wheel_l_offline = !wheel_l.connect_.check() && is_alive_5s;
  bool wheel_r_offline = !wheel_r.connect_.check() && is_alive_5s;
  bool gmy_offline = !GMY.connect_.check() && is_alive_5s;
  bool gmp_offline = !GMP.connect_.check() && is_alive_5s;
  bool both_wheels_offline = wheel_l_offline && wheel_r_offline;
  bool gimbal_joint_offline = hip_l_offline && hip_r_offline &&
                              knee_l_offline && knee_r_offline && gmy_offline &&
                              gmp_offline;
  bool stir_block =
      HAL_GetTick() - shoot.GetBlockTick() < 3000 && shoot.GetBlockTick() != 0;
  bool stir_over_temp = STIR.motor_data_.temp > 99;

  bool do_jump =
      chassis.GetChassisState() == WheelLeggedChassis::ChassisMode::JUMP_READY;
  bool jump_step200 =
      chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::STEP300;
  bool jump_step300 =
      chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::STEP200;
  bool jump_slope =
      chassis.GetJumpTarget() == WheelLeggedChassis::JumpTarget::SLOPE;

  // Draw UI
  uint8_t error_count = 0;
  DrawWarning(fric_l_offline, "e01", "FRIC_L_OFF", error_count, 10);
  DrawWarning(fric_r_offline, "e02", "FRIC_R_OFF", error_count, 10);
  DrawWarning(fric_l_warning, "e03", "FRIC_L_WARN", error_count, 11);
  DrawWarning(fric_r_warning, "e04", "FRIC_R_WARN", error_count, 11);
  DrawWarning(cv_offline, "e05", "CV_OFF", error_count, 6);
  DrawWarning(hip_l_offline && !gimbal_joint_offline, "e06", "HIP_L_OFF",
              error_count, 9);
  DrawWarning(hip_r_offline && !gimbal_joint_offline, "e07", "HIP_R_OFF",
              error_count, 9);
  DrawWarning(knee_l_offline && !gimbal_joint_offline, "e08", "KNEE_L_OFF",
              error_count, 10);

  DrawWarning(knee_r_offline && !gimbal_joint_offline, "e09", "KNEE_R_OFF",
              error_count, 10);
  DrawWarning(wheel_l_offline && !both_wheels_offline, "e10", "WHEEL_L_OFF",
              error_count, 11);
  DrawWarning(wheel_r_offline && !both_wheels_offline, "e11", "WHEEL_R_OFF",
              error_count, 11);
  DrawWarning(gmy_offline && !gimbal_joint_offline, "e12", "GMY_OFF",
              error_count, 7);
  DrawWarning(gmp_offline && !gimbal_joint_offline, "e13", "GMP_OFF",
              error_count, 7);
  DrawWarning(stir_block, "e14", "SHOOT_BLOCK", error_count, 11);
  DrawWarning(gimbal_joint_offline, "e15", "GIMBAL_JOINT_OFF", error_count, 16);
  DrawWarning(both_wheels_offline, "e16", "BOTH_WHEELS_OFF", error_count, 15);
  DrawWarning(stir_over_temp, "e17", "STIR_OVER_TEMP", error_count, 15);
  DrawWarning(stir_offline, "e18", "STIR_OFF", error_count, 8);
  DrawWarning(ultra_cap_offline, "e19", "ULTRA_CAP_OFF", error_count, 12);

  DrawWarning(do_jump && jump_step300, "m01", "STEP300", error_count, 7);
  DrawWarning(do_jump && jump_step200, "m02", "STEP200", error_count, 7);
  DrawWarning(do_jump && jump_slope, "m03", "SLOPE", error_count, 5);
}

void DrawMisc() {
  int32_t bullet_remaining = 600 - shoot.bullet_count_;
  ui.add((new IntNum("blt", 2, YELLOW, 3, 20, 1382, 460, bullet_remaining))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
}

void DrawDirection() {
  uint16_t start_angle = (uint16_t)(-GMY.motor_data_.angle - 15) % 360;
  uint16_t end_angle = (uint16_t)(-GMY.motor_data_.angle + 15) % 360;

  ui.add((new Arc("lr0", 3, GREEN, 5, 960, 540, 80, 80, start_angle, end_angle))
             ->setPriority(7)
             ->setPriorityCalcFunc(defaultPriRule));
}

void DrawJumping() {
  // TODO
  // 静态文字

  // 跳跃开启
  bool is_jump_ready =
      chassis.GetChassisState() == WheelLeggedChassis::ChassisMode::JUMP_READY;
  // 跳跃目标
  WheelLeggedChassis::JumpTarget jump_target = chassis.GetJumpTarget();
  // 当前距离
  float distance = 0;
}

// void DrawStirTemp() {
//   int32_t stir_temp = STIR.motor_data_.temp;
//   int32_t warning_temp = 90;
//   if (stir_temp >= warning_temp) {
//     ui.add((new IntNum("stir_temp", 3, PURPLE, 3, 20, 1382, 360, stir_temp))
//                ->setPriority(5)
//                ->setPriorityCalcFunc(defaultPriRule));
//   } else {
//     ui.add((new IntNum("stir_temp", 3, YELLOW, 3, 20, 1382, 360, stir_temp))
//                ->setPriority(5)
//                ->setPriorityCalcFunc(defaultPriRule));
//   }
// }
//
// void DrawTick() {
//   int32_t tick = HAL_GetTick() / 1000;
//
//   ui.add((new IntNum("tick", 4, WHITE, 3, 20, 1382, 310, tick))
//              ->setPriority(5)
//              ->setPriorityCalcFunc(defaultPriRule));
// }
//
// void DrawPitch() {
//   int32_t pitch = gimbal_imu.euler_deg_.pitch;
//
//   ui.add((new IntNum("pitch", 4, YELLOW, 3, 20, 1382, 260, pitch))
//              ->setPriority(5)
//              ->setPriorityCalcFunc(defaultPriRule));
// }
//
// void DrawYaw() {
//   float yaw = gimbal_imu.euler_deg_.yaw;
//
//   ui.add((new FloatNum("yaw", 4, YELLOW, 3, 20, 4, 1282, 260, yaw))
//              ->setPriority(5)
//              ->setPriorityCalcFunc(defaultPriRule));
// }
