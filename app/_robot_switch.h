#ifndef RM_WHEEL_LEGGED_ROBOT_APP_ROBOT_SWITCH_H_
#define RM_WHEEL_LEGGED_ROBOT_APP_ROBOT_SWITCH_H_

// --- [BEGIN] switch your robot manually [BEGIN] ---
// options:
//      ROBOT_NATIONAL_SILVER   银翼杀手
//      ROBOT_NATIONAL_BLACK    暗黑骑士
//      ROBOT_LEAGUE_HERO    省赛平衡英雄
#define ROBOT_LEAGUE_HERO true
// ----- [END] switch your robot manually [END] -----

// Only chassis controller for testing
// #define NO_GIMBAL

#ifndef ROBOT_NATIONAL_SILVER  // 银翼杀手
#define ROBOT_NATIONAL_SILVER false
#else
#define CHASSIS_PARAMETER_PATH "./chassis_parameter/national_silver.h"
#endif
#ifndef ROBOT_NATIONAL_BLACK  // 暗黑骑士
#define ROBOT_NATIONAL_BLACK false
#else
#define CHASSIS_PARAMETER_PATH "./chassis_parameter/national_black.h"
#endif
#ifndef ROBOT_LEAGUE_HERO  // 省赛平衡英雄
#define ROBOT_LEAGUE_HERO false
#else
#define CHASSIS_PARAMETER_PATH "./chassis_parameter/league_hero.h"
#endif

#endif  // RM_WHEEL_LEGGED_ROBOT_APP_ROBOT_SWITCH_H_
