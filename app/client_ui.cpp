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
void DrawCounterHero();
void DrawGrid();
void DrawTof();
void DrawTestString();
void DrawId();
void DrawFortress();
void DrawPosture();

int loopcount = 0;

const uint8_t ui_func_num = 11;
UIFunc_t ui_func[]{DrawCap,     DrawAmmo,     DrawError,      DrawAutoAim,
                   DrawHeading, DrawTof,      DrawJumping,    DrawId,
                   DrawPosture, DrawFortress, DrawCounterHero};

// layer数字小的在上面 覆盖下面的
// float的有效位数没用 实际上发出去的就是数字*1000 客户端把收到的数/1000再显示
// float必须是正数
// 数字的size可以认为是字宽 坐标从左上角开始
// line的width是以自己为中心 两边各一半 加起来是width
// 矩形width会以自己为中心往外画
// layer 0-9
// 圆弧顺时针为正

void DrawCap() {
  // 5.4F max 26V 1825.2J
  const float ui_cap_voltage_min = 20.f;                            // 18V
  const float cap_voltage_max = 26.5f;                              // 26V
  const float cap_voltage = ultra_cap.cap_voltage_;  // V
  const float cap_energy = 0.5f * 5.4f * powf(cap_voltage, 2);      // J
  const float energy_percent = cap_energy / 1825.2f;
  Color color =
      cap_voltage > ui_cap_voltage_min && cap_voltage < cap_voltage_max
          ? GREEN
          : PURPLE;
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
  ui.add((new FloatNum("rc2", 2, color, 4, 35, 1, 540, 830,
                       ultra_cap.cap_voltage_))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule));
  // 速度上限
  ui.add((new FloatNum("spm", 2, CYAN, 3, 20, 2, 1250, 815,
                       chassis.KinematicLimit().velocity_max))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule));
  // 无线充电电压显示
        ui.add((new FloatNum("rc3", 2, color, 4, 35, 1, 540, 880,
                         ultra_cap.wpt_voltage_))
                 ->setPriority(2)
                 ->setPriorityCalcFunc(defaultPriRule));
}

void DrawWarning(bool flag, const char name[3], const char* message,
                 uint8_t& error_count, uint8_t length) {
  uint16_t line_space = 40;
  if (flag) {
    ui.add((new Str(name, 1, YELLOW, 20, length, 3, 1500,
                    800 - line_space * error_count, message))
               ->setPriority(2)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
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
      HAL_GetTick() - shoot.GetBlockTick() < 1000 && shoot.GetBlockTick() != 0;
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
  const int16_t bullet_remaining = 951 - shoot.bullet_count_;
  ui.add((new IntNum("blt", 7, YELLOW, 4, 30, 1250, 520, bullet_remaining))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));

  const int16_t projectile_allowance = static_cast<int16_t>(
      referee.projectile_allowance_.projectile_allowance_17mm);
  ui.add((new IntNum("pal", 7, projectile_allowance < 25 ? PURPLE : CYAN, 5, 40,
                     960 - 50, 540 + 50, projectile_allowance))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
  if (projectile_allowance < 5) {
    ui.add((new Line("dn1", 2, TEAM_COLOR, 20, 960 - 100, 540 + 200, 960 + 100, 540 + 200))
               ->setPriority(10)
               ->setPriorityCalcFunc(defaultPriRule));
    ui.add((new Line("dn2", 2, TEAM_COLOR, 20, 960 - 100, 540, 960 + 100, 540))
               ->setPriority(10)
               ->setPriorityCalcFunc(defaultPriRule));
    ui.add((new Line("dn3", 2, TEAM_COLOR, 20, 960 - 100, 540 - 200, 960 + 100, 540 - 200))
               ->setPriority(10)
               ->setPriorityCalcFunc(defaultPriRule));
    ui.add((new Line("dn4", 2, TEAM_COLOR, 20, 960 - 200, 540 - 400, 960 + 200, 540 - 400))
               ->setPriority(10)
               ->setPriorityCalcFunc(defaultPriRule));
    ui.add((new Line("dn5", 2, TEAM_COLOR, 20, 960 - 120, 540 + 200, 960 - 120, 540 - 200))
               ->setPriority(10)
               ->setPriorityCalcFunc(defaultPriRule));
    ui.add((new Line("dn6", 2, TEAM_COLOR, 20, 960 + 120, 540 + 200, 960 + 120, 540 - 200))
               ->setPriority(10)
               ->setPriorityCalcFunc(defaultPriRule));
    ui.add((new Line("dn7", 2, TEAM_COLOR, 20, 960 + 220, 540 + 200, 960 + 220, 540 - 200))
               ->setPriority(10)
               ->setPriorityCalcFunc(defaultPriRule));
    ui.add((new Line("dn8", 2, TEAM_COLOR, 20, 960 + 220, 540 - 250, 960 + 220, 540 - 270))
               ->setPriority(10)
               ->setPriorityCalcFunc(defaultPriRule));
  } else {
    ui.del("dn1");
    ui.del("dn2");
    ui.del("dn3");
    ui.del("dn4");
    ui.del("dn5");
    ui.del("dn6");
    ui.del("dn7");
    ui.del("dn8");
  }
}

void DrawJumping() {
  // 静态文字
  // j01: 跳跃目标
  // j02: 跳跃ON / OFF
  uint16_t x[3] = {900, 900, 860};
  uint16_t y[3] = {180, 120, 60};
  if (HAL_GetTick() % 5000) {
    ui.add((new Str("jt1", 4, ORANGE, 20, 5, 4, 900, 180, "SLOPE"))
               ->setPriority(2)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
    ui.add((new Str("jt2", 4, ORANGE, 20, 7, 4, 900, 120, "STAIR"))
               ->setPriority(2)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
    //    ui.add((new Str("jt3", 4, ORANGE, 20, 7, 4, 860, 60, "STEP200"))
    //               ->setPriority(2)
    //               ->setPriorityCalcFunc(relativeStaticPriRule)
    //               ->setStaticContent());
  }
  // 跳跃开启
  bool can_jump = chassis.GetChassisState() ==
                      WheelLeggedChassis::ChassisMode::JUMP_READY &&
                  !chassis.tof_data_.reset_flag;
  Color color;
  WheelLeggedChassis::JumpTarget jump_target = chassis.GetJumpTarget();
  uint16_t x_, y_;
  if (can_jump) {
    color = PURPLE;
  } else {
    color = YELLOW;
  }

  if (jump_target == WheelLeggedChassis::JumpTarget::SLOPE) {
    x_ = x[0] - 40;
    y_ = y[0] - 10;
  } else if (jump_target == WheelLeggedChassis::JumpTarget::JUMP_STAIR) {
    x_ = x[1] - 40;
    y_ = y[1] - 10;
  } else if (jump_target == WheelLeggedChassis::JumpTarget::STEP200) {
    x_ = x[2] - 40;
    y_ = y[2] - 10;
  }
  //  if (ultra_cap.rx_msg_.input_voltage < 10) {
  //    color = GREEN;
  //  }
  ui.del("jRT");
  ui.add((new Circle("jRT", 4, color, 5, x_, y_, 8))
             ->setPriority(10)
             ->setPriorityCalcFunc(relativeStaticPriRule)
             ->setStaticContent());
}

void DrawHeading() {
  int16_t heading_angle = GMY.motor_data_.angle;
  const int16_t angle_span = 20;
  heading_angle =
      math::loopLimit(heading_angle, 0 + angle_span, 360 + angle_span);
  bool flying = chassis.GetSlopeMode() == WheelLeggedChassis::SlopeMode::ON;
  ui.add((new Arc("hed", 8, flying ? PURPLE : GREEN, flying ? 7 : 9, 1920 / 2,
                  1080 / 2, 100, 100, heading_angle - angle_span,
                  heading_angle + angle_span))
             ->setPriority(10)
             ->setPriorityCalcFunc(defaultPriRule));
}

void DrawAutoAim() {
  // aim mode
  CVMode cv_mode = cv_comm.mode_;
  uint16_t mode_select_x = 605 + static_cast<uint8_t>(cv_mode) * 100;
  ui.add((new Str("amd", 3, WHITE, 20, 5, 2, 710, 770, "AIM  ENGY ANTI"))
             ->setPriority(5)
             ->setPriorityCalcFunc(relativeStaticPriRule)
             ->setStaticContent());
  ui.add((new Rect("asl", 3, WHITE, 2, mode_select_x, 745, mode_select_x + 80,
                   770))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
  // 相机视野
  const uint16_t fov_x_start = 1920 / 2 - 250, fov_y_start = 1080 / 2 - 200,
                 fov_x_end = 1920 / 2 + 250, fov_y_end = 1080 / 2 + 200;
  Color fov_color = WHITE;
  // 是否检测到敌人
  const bool enemy_detected = !autoaim.status_.idle_flag;
  // 自瞄距离
  const float enemy_distance = autoaim.status_.dist;
  // 敌人血量
  const uint8_t enemy_id = autoaim.status_.enemy_id;
  uint16_t enemy_hp = 999;
  switch (enemy_id) {
    case 1: enemy_hp = referee.enemy_robot_hp.enemy_1_robot_HP; break;
    case 2: enemy_hp = referee.enemy_robot_hp.enemy_2_robot_HP; break;
    case 3: enemy_hp = referee.enemy_robot_hp.enemy_3_robot_HP; break;
    case 4: enemy_hp = referee.enemy_robot_hp.enemy_4_robot_HP; break;
    case 0: enemy_hp = referee.enemy_robot_hp.enemy_7_robot_HP; break;
    case 6: enemy_hp = referee.enemy_robot_hp.enemy_outpost_HP; break;
    case 7: // 7 = 8
    case 8: enemy_hp = referee.enemy_robot_hp.enemy_base_HP; break;
  }

  if (!cv_comm.aim_shoot_connect_.check()) {
    fov_color = BLACK;
  } else if (autoaim.status_.shoot_flag) {
    fov_color = PURPLE;
  } else if (enemy_detected) {
    fov_color = ORANGE;
  }
  ui.add((new Rect("fov", 3, fov_color, 3, fov_x_start, fov_y_start, fov_x_end,
                   fov_y_end))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule));

  if (!cv_comm.aim_shoot_connect_.check() || !enemy_detected) {
    ui.del("aa1").del("aa2").del("aa3");
    return;
  }
  // distance
  ui.add((new FloatNum("aa1", 3, YELLOW, 3, 25, 4, 1050, 1080 / 2 + 40,
                       enemy_distance))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule));
  // hp
  ui.add((new IntNum("aa2", 3, PURPLE, 4, 25, 0, 0, enemy_hp))
             ->setRelativePos("aa1", 0, -50)
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule));
  // enemy id
  ui.add((new IntNum("aa3", 3, CYAN, 3, 30, 1130, 700, enemy_id))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule));
}

void DrawCounterHero() {
  // 自己是红方还是蓝方
  const bool is_self_on_red = referee.robot_status_.robot_id < 100;
  const bool is_enemy_on_red = !is_self_on_red;

  // 敌方英雄是否买活 判断条件为血量增加>=200
  static uint16_t enemy_hero_hp = 0;
  static uint16_t enemy_hero_last_hp = 0;
  static uint32_t instant_revive_tick = 0;
  enemy_hero_last_hp = enemy_hero_hp;
  enemy_hero_hp = referee.enemy_robot_hp.enemy_1_robot_HP;
  bool instant_revive =
      enemy_hero_hp - enemy_hero_last_hp >= 200;  // 血量增加>=200
  if (instant_revive) {
    instant_revive_tick = HAL_GetTick();
  }
  if (HAL_GetTick() - instant_revive_tick < 7000) {
    ui.add((new Str("rev", 3, PURPLE, 30, 5, 4, 850, 420, "HERO REVIVE!"))
               ->setPriority(20)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
  } else {
    ui.del("rev");
  }

  // 敌方英雄是否在己方基地里
  bool enemy_hero_in_base = false;
  if (referee.map_robot_data_.opponent_hero_position_x == 0 &&
      referee.map_robot_data_.opponent_hero_position_y == 0) {
    enemy_hero_in_base = false;
  } else if ((is_self_on_red &&
              referee.map_robot_data_.opponent_hero_position_x < 1400 - 600) ||
             (!is_self_on_red &&
              referee.map_robot_data_.opponent_hero_position_x > 1400 + 600)) {
    enemy_hero_in_base = true;
  }
  if (enemy_hero_in_base) {
    ui.add((new Str("hib", 3, PURPLE, 20, 5, 4, 850, 320, "HERO IN BASE"))
               ->setPriority(20)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
  } else {
    ui.del("hib");
  }

  // 敌方英雄是否要飞坡
  bool enemy_hero_fly = false;
  if (referee.map_robot_data_.opponent_hero_position_x == 0 &&
      referee.map_robot_data_.opponent_hero_position_y == 0) {
    enemy_hero_fly = false;
  } else if (false) {  // TODO
    enemy_hero_fly = true;
  }
  if (enemy_hero_fly) {
    ui.add((new Str("hfy", 3, CYAN, 30, 5, 4, 1050, 320, "HERO FLY"))
               ->setPriority(20)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
  } else {
    ui.del("hfy");
  }

  // 己方基地是否被攻击
  static uint16_t base_hp = 5000;
  static uint16_t base_last_hp = 5000;
  static uint32_t base_attacked_tick = 0;
  base_last_hp = base_hp;
  base_hp = referee.game_robot_HP_.ally_base_HP;

  bool base_attacked = base_last_hp > base_hp;  // 血量减少
  if (base_attacked) {
    base_attacked_tick = HAL_GetTick();
  }
  if (HAL_GetTick() - base_attacked_tick < 3000) {
    ui.add((new Str("bat", 3, PURPLE, 20, 5, 4, 850, 320 - 25, "BASE ATK"))
               ->setPriority(20)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
  } else {
    ui.del("bat");
  }
}

void DrawFortress() {
  // 己方堡垒是否被占领中
  bool fortress_occupied = (referee.event_data_.event_data >> 25 & 0x03) == 2;

  if (fortress_occupied) {
    ui.add(
        (new Str("frt", 3, PURPLE, 20, 5, 4, 850, 320 - 25 - 25, "FORTRESS!"))
            ->setPriority(2)
            ->setPriorityCalcFunc(relativeStaticPriRule)
            ->setStaticContent());
  } else {
    ui.del("frt");
  }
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

void DrawTof() {
  int left_dis = chassis.tof_data_.left_dis * 1000;
  int right_dis = chassis.tof_data_.right_dis * 1000;
  int closet_dis = chassis.tof_data_.closet_dis * 1000;
  int center_dis = chassis.tof_data_.center_dis * 1000;
  int kf_r = chassis.tof_data_.r_data_.r;
  int delta_theta_b =
      math::rad2deg(chassis.x().theta_b + chassis.tof_data_.r_data_.theta_tof -
                    chassis.tof_data_.r_data_.theta_0) *
      10;
  int s_dot = chassis.x().s_dot * 1000;
  ui.add((new IntNum("ldt", 7, YELLOW, 3, 20, 50, 800, left_dis))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
  ui.add((new IntNum("rdt", 7, YELLOW, 3, 20, 50, 770, right_dis))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
  ui.add((new IntNum("edt", 7, TEAM_COLOR, 3, 20, 50, 740, center_dis))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
  ui.add((new IntNum("kfr", 7, YELLOW, 3, 20, 50, 710, kf_r))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
  ui.add((new IntNum("sdt", 7, YELLOW, 3, 20, 50, 680, s_dot))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
  ui.add((new IntNum("dth", 7, YELLOW, 3, 20, 50, 650, delta_theta_b))
             ->setPriority(5)
             ->setPriorityCalcFunc(defaultPriRule));
}

void DrawId() {
#if ROBOT_NATIONAL_BLACK
  char robot_name[5] = "BLK0";
  Color color = BLACK;
#elif ROBOT_NATIONAL_SILVER
  char robot_name[5] = "SLV0";
  Color color = WHITE;
#elif ROBOT_NATIONAL_GOLD
  char robot_name[5] = "GLD0";
  Color color = YELLOW;
#else
  char robot_name[5] = "###0";
  Color color = TEAM_COLOR;
#endif
  uint16_t car_id = referee.robot_status_.robot_id % 100;
  if (car_id == 3) {
    robot_name[3] = '3';
  } else if (car_id == 4) {
    robot_name[3] = '4';
  }
  ui.add((new Str("cID", 3, color, 20, 4, 3, 1300, 60, robot_name))
             ->setPriority(10)
             ->setPriorityCalcFunc(relativeStaticPriRule)
             ->setStaticContent());
}

void DrawTestString() {
  if (HAL_GetTick() % 1000 < 500) {
    ui.add((new Str("tst", 3, CYAN, 20, 5, 4, 960 - 200, 540, "hello"))
               ->setPriority(1)
               ->setPriorityCalcFunc(relativeStaticPriRule)
               ->setStaticContent());
  } else {
    ui.del("tst");
  }
}

void DrawPosture() {
  float length_l = chassis.l().l_l;
  float phi_2_l = chassis.l().phi_2_l;
  float theta_l = chassis.x().theta_ll;
  float length_r = chassis.l().l_r;
  float phi_2_r = chassis.l().phi_2_r;
  float theta_r = chassis.x().theta_lr;
  uint16_t meter2pixel = 300;  // 1m = 300 pixel

  float thigh_length = 0.21;
  // left leg
  UIPoint hip_left{1600, 400};
  UIPolarVec thigh_left{static_cast<int16_t>(thigh_length * meter2pixel),
                        theta_l - 0.5f * PI - phi_2_l};
  UIPoint knee_left = hip_left + polar2Point(thigh_left);
  UIPolarVec leg_left{static_cast<int16_t>(length_l * meter2pixel),
                      theta_l - 0.5f * PI};
  UIPoint wheel_left = hip_left + polar2Point(leg_left);

  // right leg
  UIPoint hip_right{1750, 400};
  UIPolarVec thigh_right{static_cast<int16_t>(thigh_length * meter2pixel),
                         theta_r - 0.5f * PI - phi_2_r};
  UIPoint knee_right = hip_right + polar2Point(thigh_right);
  UIPolarVec leg_right{static_cast<int16_t>(length_r * meter2pixel),
                       theta_r - 0.5f * PI};
  UIPoint wheel_right = hip_right + polar2Point(leg_right);

  // left thigh
  ui.add((new Line("tgl", 7, GREEN, 3, 0, 0, 0, 0))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule)
             ->setPos(hip_left, true)
             ->setPos(knee_left, false));
  // left calf
  ui.add((new Line("cfl", 7, GREEN, 3, 0, 0, 0, 0))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule)
             ->setPos(knee_left, true)
             ->setPos(wheel_left, false));
  // right thigh
  ui.add((new Line("tgr", 7, GREEN, 3, 0, 0, 0, 0))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule)
             ->setPos(hip_right, true)
             ->setPos(knee_right, false));
  // right calf
  ui.add((new Line("cfr", 7, GREEN, 3, 0, 0, 0, 0))
             ->setPriority(2)
             ->setPriorityCalcFunc(defaultPriRule)
             ->setPos(knee_right, true)
             ->setPos(wheel_right, false));
}

void DrawLane() {
  // 车道线
  ui.add((new Line("la1", 6, PINK, 2, 0, 0, 0, 0))
             ->setPriority(10)
             ->setPriorityCalcFunc(relativeStaticPriRule)
             ->setStaticContent());
  ui.add((new Line("la2", 6, PINK, 2, 0, 0, 0, 0))
             ->setPriority(10)
             ->setPriorityCalcFunc(relativeStaticPriRule)
             ->setStaticContent());
}