/**
******************************************************************************
* @file    client_ui.cpp
* @brief   每个机器人的UI
******************************************************************************
* Copyright (c) 2023 Team JiaoLong-SJTU
* All rights reserved.
******************************************************************************
*/

/*
 /$$   /$$  /$$$$$$  /$$
| $$$ | $$ /$$__  $$| $$
| $$$$| $$| $$  \ $$| $$
| $$ $$ $$| $$  | $$| $$
| $$  $$$$| $$  | $$|__/
| $$\  $$$| $$  | $$
| $$ \  $$|  $$$$$$/ /$$
|__/  \__/ \______/ |__/


  /$$$$$$  /$$$$$$$$ /$$$$$$$  /$$$$$$ /$$   /$$  /$$$$$$  /$$
 /$$__  $$|__  $$__/| $$__  $$|_  $$_/| $$$ | $$ /$$__  $$| $$
| $$  \__/   | $$   | $$  \ $$  | $$  | $$$$| $$| $$  \__/| $$
|  $$$$$$    | $$   | $$$$$$$/  | $$  | $$ $$ $$| $$ /$$$$| $$
 \____  $$   | $$   | $$__  $$  | $$  | $$  $$$$| $$|_  $$|__/
 /$$  \ $$   | $$   | $$  \ $$  | $$  | $$\  $$$| $$  \ $$
|  $$$$$$/   | $$   | $$  | $$ /$$$$$$| $$ \  $$|  $$$$$$/ /$$
 \______/    |__/   |__/  |__/|______/|__/  \__/ \______/ |__/

Str必须设置成STATIC!!!
想要画Str 只能画static 刷新前要再delete
并且一个刷新周期内只能同时del或draw
*/

#include "client_ui.h"
#include "app/_robot_switch.h"
#include "app/autoaim.h"
#include "app/board_comm.h"
#include "app/control.h"
#include "app/gimbal.h"
#include "app/imu_monitor.h"
#include "app/motor_monitor.h"
#include "app/shoot.h"
#include "app/wheel_legged_chassis.h"
#include "base/bsp/bsp_buzzer.h"
#include "base/bsp/bsp_led.h"
#include "base/cap_comm/cap_comm.h"
#include "base/common/math.h"
#include "base/cv_comm/cv_comm.h"
#include "base/imu/imu_comm.h"
#include "base/referee_comm/referee_comm.h"
#include "base/referee_comm/referee_ui.h"
#include "base/remote/remote.h"
#include "base/remote/wfly.h"
#include "base/servo/servo.h"
#include "base/tof_comm/tof_comm.h"
#include "lib/RTT/SEGGER_RTT.h"

extern CapComm ultra_cap;
extern WheelLeggedChassis chassis;
extern Gimbal gimbal;
extern CVComm cv_comm;
extern RC rc;
extern RefereeComm referee;
extern UI ui;
extern BoardComm board_comm;
extern ImuComm imu_comm;
extern TOFComm tof_comm;
extern Shoot shoot;
extern BoardLed led;
extern Autoaim autoaim;
extern BoardBuzzer buzzer;

// UI function prototypes
void DrawCap();
void DrawError();
void DrawAmmo();
void DrawJumping();
void DrawAutoAim();
void DrawHeading();
void DrawDamage();
void DrawCounterHero();
void DrawGrid();

extern bool boost_mode;
int loopcount = 0;

const uint8_t ui_func_num = 6 - 1;
UIFunc_t ui_func[]{DrawCap, DrawAmmo, DrawAutoAim, DrawHeading,
                   DrawDamage /*, DrawDrid*/};

// layer数字小的在上面 覆盖下面的
// float的有效位数没用 实际上发出去的就是数字*1000 客户端把收到的数/1000再显示
// float必须是正数
// 数字的size可以认为是字高 坐标从左上角开始
// line的width是以自己为中心 两边各一半 加起来是width
// 矩形width会以自己为中心往外画
// layer 0-9
// 圆弧顺时针为正

void DrawCap() {
  // 5.4F max 26V 1825.2J
  const float cap_voltage_min = 18.f;                               // 18V
  const float cap_voltage = ultra_cap.rx_msg_.cap_voltage * 1e-3f;  // V
  const float cap_energy = 0.5f * 5.4f * powf(cap_voltage, 2);      // J
  const float energy_percent = cap_energy / 1825.2f;

  const Color color = cap_voltage > cap_voltage_min ? GREEN : PURPLE;

  // 电容条
  ui.add((new Rect("rc0", 2, TEAM_COLOR, 8, 700, 800 - 15, 700 + 500, 800 + 15))
             ->setPriority(3)
             ->setPriorityCalcFunc(relativeStaticPriRule)
             ->setStaticContent())
      .add((new Line("rc1", 2, color, 28, 700, 800, 700 + 500 * energy_percent,
                     800))
               ->setPriority(1)
               ->setPriorityCalcFunc(defaultPriRule));
  // 电压显示
  ui.add((new FloatNum("rc2", 2, YELLOW, 3, 20, 4, 600 + 10, 800 + 10,
                       (ultra_cap.rx_msg_.cap_voltage / 100) / 10.f))
             ->setPriority(2)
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

void DrawAmmo() {
  const int32_t bullet_remaining = 950 + 1 - shoot.bullet_count_;
  ui.add((new IntNum("blt", 7, YELLOW, 3, 20, 1450, 500 + 20, bullet_remaining))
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

void DrawHeading() {
  int16_t heading_angle = GMY.motor_data_.angle;
  int16_t angle_size = 20;
  heading_angle =
      math::loopLimit(heading_angle, 0 + angle_size, 360 + angle_size);
  ui.add((new Arc("hed", 8, GREEN, 5, 1920 / 2, 1080 / 2, 100, 100,
                  heading_angle - angle_size, heading_angle + angle_size))
             ->setPriority(4)
             ->setPriorityCalcFunc(defaultPriRule));
}

void DrawDamage() {
  static uint16_t last_HP = 0;
  static uint16_t current_HP = 0;
  static uint32_t last_hurt_tick = 0;
  current_HP = referee.robot_status_.current_HP;
  bool get_hurt = current_HP - last_HP < 0;

  if (referee.hurt_data_.HP_deduction_reason != 0 ||
      (!get_hurt && HAL_GetTick() - last_hurt_tick > 3000)) {
    ui.del("hag");  // hurt angle
  } else {
    if (get_hurt) {
      last_hurt_tick = HAL_GetTick();
    }
    int16_t heading_angle = GMY.motor_data_.angle;
    int16_t armor_angle = referee.hurt_data_.armor_id *
                          90;  // 受击装甲板相对于车头的角度，逆时针为正 TODO???
    int16_t damage_angle = heading_angle - armor_angle;
    int16_t angle_size = 20;
    damage_angle =
        math::loopLimit(damage_angle, 0 + angle_size, 360 + angle_size);
    ui.add((new Arc("hag", 8, PURPLE, 5, 1920 / 2, 1080 / 2, 150, 150,
                    damage_angle - angle_size, damage_angle + angle_size))
               ->setPriority(4)
               ->setPriorityCalcFunc(defaultPriRule));
  }
  last_HP = current_HP;
}

// TODO: 调整参数符合实际图传画面
void DrawAutoAim() {
  // 相机视野
  const uint16_t fov_x_start = 1920 / 2 - 300, fov_y_start = 1080 / 2 - 300,
                 fov_x_end = 1920 / 2 + 300, fov_y_end = 1080 / 2 + 300;
  ui.add((new Rect("fov", 3, BLACK, 1, fov_x_start, fov_y_start, fov_x_end,
                   fov_y_end))
             ->setPriority(1)
             ->setPriorityCalcFunc(relativeStaticPriRule)
             ->setStaticContent());
  // 是否检测到敌人
  const bool enemy_detected = !autoaim.status_.idle_flag;
  if (!cv_comm.aim_shoot_connect_.check() || !enemy_detected) {
    ui.del("aa1").del("aa2").del("aa3");
    return;
  }
  // 自瞄距离
  const float enemy_distance = autoaim.status_.dist;
  // 装甲板框
  const float k = -200;
  const float b = 100;
  const float yaw_offset =
      sinf(math::deg2rad(autoaim.status_.relative_yaw)) * enemy_distance * k;
  const float pitch_offset =
      sinf(math::deg2rad(autoaim.status_.relative_pitch)) * enemy_distance * k +
      b;
  const float x_pos = 1920 / 2 + yaw_offset;
  const float y_pos = 1080 / 2 + pitch_offset;
  const uint8_t radius = 20;
  if (x_pos < fov_x_start || x_pos > fov_x_end || y_pos < fov_y_start ||
      y_pos > fov_y_end) {
    // 如果装甲板在视野外则不画
    ui.del("aa1").del("aa2").del("aa3");
    return;
  }
  ui.add((new Circle("aa1", 3, autoaim.status_.shoot_flag ? PURPLE : ORANGE, 5,
                     x_pos, y_pos, radius))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule));
  ui.add((new FloatNum("aa2", 3, YELLOW, 3, 20, 4, 1300, 700, enemy_distance))
             ->setRelativePos("aa1", 50, 30)
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule));
  // 敌人血量
  const uint8_t enemy_id = autoaim.status_.enemy_id;
  // true for RED, false for BLUE
  const bool enemy_on_red_side =
      referee.robot_status_.robot_id < 100 ? true : false;
  uint16_t enemy_hp = 0;
  if (enemy_on_red_side) {
    if (enemy_id == 1) {
      enemy_hp = referee.game_robot_HP_.red_1_robot_HP;
    } else if (enemy_id == 2) {
      enemy_hp = referee.game_robot_HP_.red_2_robot_HP;
    } else if (enemy_id == 3) {
      enemy_hp = referee.game_robot_HP_.red_3_robot_HP;
    } else if (enemy_id == 4) {
      enemy_hp = referee.game_robot_HP_.red_4_robot_HP;
    }
  } else {
    if (enemy_id == 1) {
      enemy_hp = referee.game_robot_HP_.blue_1_robot_HP;
    } else if (enemy_id == 2) {
      enemy_hp = referee.game_robot_HP_.blue_2_robot_HP;
    } else if (enemy_id == 3) {
      enemy_hp = referee.game_robot_HP_.blue_3_robot_HP;
    } else if (enemy_id == 4) {
      enemy_hp = referee.game_robot_HP_.blue_4_robot_HP;
    }
  }
  ui.add((new IntNum("aa3", 3, YELLOW, 3, 20, 0, 0, enemy_hp))
             ->setRelativePos("aa1", 50, 0)
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule));
}

// TODO
void DrawCounterHero() {
  static uint16_t enemy_hero_hp = 0;
  static uint16_t enemy_hero_last_hp = 0;
  // 自己是红方还是蓝方
  bool is_self_on_red = referee.robot_status_.robot_id < 100 ? true : false;
  bool is_enemy_on_red = !is_self_on_red;
  // 敌方英雄是否买活 判断条件为血量增加>=200
  enemy_hero_last_hp = enemy_hero_hp;
  if (is_enemy_on_red) {
    enemy_hero_hp = referee.game_robot_HP_.red_1_robot_HP;
  } else {
    enemy_hero_hp = referee.game_robot_HP_.blue_1_robot_HP;
  }
  bool instant_revive =
      enemy_hero_hp - enemy_hero_last_hp >= 200;  // 血量增加>=200
  // 敌方英雄是否在己方基地里
  // if (referee.map_robot_data_.hero_position_x != 0) {
  //   if (enemy_color == TeamColor::RED) {
  //
}

void DrawGrid() {
  // 画UI定位用 grid vertical and grid horizontal
  for (int i = 1; i <= 20; ++i) {
    char name[3];
    name[0] = 'g';
    name[1] = 'v';
    name[2] = '!' + i;
    ui.add((new Line(name, 5, BLACK, 1, i * 100, 1, i * 100, 1079))
               ->setPriority(1)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
  }
  for (int i = 1; i <= 10; ++i) {
    char name[3];
    name[0] = 'g';
    name[1] = 'h';
    name[2] = '!' + i;
    ui.add((new Line(name, 5, BLACK, 1, 1, i * 100, 1919, i * 100))
               ->setPriority(1)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
  }
}
