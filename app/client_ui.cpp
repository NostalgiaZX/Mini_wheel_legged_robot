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
void DrawJumping();

extern UI ui;
extern CapComm ultra_cap;
extern CVComm cv_comm;
extern WheelLeggedChassis chassis;
extern RefereeComm referee;
extern TOFComm tof_comm;
extern Shoot shoot;

extern bool boost_mode;
int loopcount = 0;

UIFunc_t ui_func[]{DrawCap, DrawError, DrawMisc, DrawJumping};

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
  // return;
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
  bool ultra_cap_offline = !ultra_cap.connect_.check() && is_alive_5s;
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
}

void DrawMisc() {
  int32_t bullet_remaining = 600 - shoot.bullet_count_;
  ui.add((new IntNum("blt", 2, YELLOW, 3, 20, 1382, 460, bullet_remaining))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
}

void DrawJumping() {
  // 静态文字
  // j01: 跳跃目标
  // j02: 跳跃ON / OFF
  if (loopcount < 5) {
    loopcount++;
    ui.add((new Str("jt1", 4, YELLOW, 15, 5, 4, 900, 180, "SLOPE"))
               ->setPriority(1)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
    ui.add((new Str("jt2", 4, YELLOW, 15, 5, 4, 880, 120, "STEP300"))
               ->setPriority(1)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
    ui.add((new Str("jt3", 4, YELLOW, 15, 5, 4, 860, 60, "STEP200"))
               ->setPriority(1)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
  } else {
    // 跳跃开启
    bool can_jump = chassis.GetChassisState() ==
                        WheelLeggedChassis::ChassisMode::JUMP_READY &&
                    !chassis.tof_data_.reset_flag;
    Color color;
    char graphic_name[3];
    graphic_name[0] = 'j';
    graphic_name[1] = 't';
    WheelLeggedChassis::JumpTarget jump_target = chassis.GetJumpTarget();

    if (can_jump) {
      color = PURPLE;
    } else {
      color = YELLOW;
    }

    if (jump_target == WheelLeggedChassis::JumpTarget::SLOPE) {
      graphic_name[2] = '1';
    } else if (jump_target == WheelLeggedChassis::JumpTarget::STEP300) {
      graphic_name[2] = '2';
    } else if (jump_target == WheelLeggedChassis::JumpTarget::STEP200) {
      graphic_name[2] = '3';
    }
    ui.del("jRT");
    ui.add((new Str("jRT", 4, color, 20, 2, 4, 0, 0, "->"))
               ->setPriority(1)
               ->setRelativePos(graphic_name, -40, 0)
               ->setPriorityCalcFunc(defaultPriRule));
    // if (can_jump) {
    //   ui.add((new Str("jON", 4, YELLOW, 20, 3, 4, 0, 0, "ON!"))
    //              ->setPriority(1)
    //              ->setRelativePos("j02", 0, -40)
    //              ->setPriorityCalcFunc(defaultPriRule));
    //   ui.del("jOF");
    // } else {
    //   ui.del("jON");
    //   ui.add((new Str("jOF", 4, YELLOW, 20, 4, 4, 0, 0, "OFF!"))
    //              ->setPriority(1)
    //              ->setRelativePos("j02", 0, -40)
    //              ->setPriorityCalcFunc(defaultPriRule));
    // }
    // 跳跃目标
    // jt1: 300
    // jt2: 200
    // jt3: slope

    // if (jump_target == WheelLeggedChassis::JumpTarget::STEP300) {
    //   ui.add((new Str("jt1", 4, YELLOW, 20, 4, 4, 0, 0, "STEP300"))
    //              ->setPriority(4)
    //              ->setRelativePos("j01", 0, -40)
    //              ->setPriorityCalcFunc(defaultPriRule))
    //       .del("jt2")
    //       .del("jt3");
    // } else if (jump_target == WheelLeggedChassis::JumpTarget::STEP200) {
    //   ui.del("jt1")
    //       .add((new Str("jt2", 4, YELLOW, 20, 4, 4, 0, 0, "STEP200"))
    //                ->setPriority(4)
    //                ->setRelativePos("j01", 0, -40)
    //                ->setPriorityCalcFunc(defaultPriRule))
    //       .del("jt3");
    //
    // } else if (jump_target == WheelLeggedChassis::JumpTarget::SLOPE) {
    //   ui.del("jt1").del("jt2").add(
    //       (new Str("jt3", 4, YELLOW, 20, 4, 4, 0, 0, "SLOPE"))
    //           ->setPriority(4)
    //           ->setRelativePos("j01", 0, -40)
    //           ->setPriorityCalcFunc(defaultPriRule));
    // } else {
    //   ui.del("jt1").del("jt2").del("jt3");
    // }
    // // 当前距离 TODO
    // float distance = 0;
  }
}
