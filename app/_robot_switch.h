#ifndef ROBOT_SWITCH_H
#define ROBOT_SWITCH_H

// --- [BEGIN] switch your robot manually [BEGIN] ---
// options:
//      ROBOT_NATIONAL_SILVER   银翼杀手
//      ROBOT_NATIONAL_BLACK    黑武士
//      ROBOT_LEAGUE_HERO       省赛平衡英雄
//      ROBOT_NATIONAL_GOLD     金色飞贼
//      ROBOT_BALANCED_VERSION  平衡版
#define ROBOT_NATIONAL_GOLD true
// ----- [END] switch your robot manually [END] -----

// Only chassis controller for testing
// #define NO_GIMBAL

#ifndef ROBOT_NATIONAL_SILVER  // 银翼杀手
#define ROBOT_NATIONAL_SILVER false
#else
#define CHASSIS_PARAMETER_PATH "./chassis_parameter/national_silver.h"
#endif
#ifndef ROBOT_NATIONAL_BLACK  // 黑武士
#define ROBOT_NATIONAL_BLACK false
#else
#define CHASSIS_PARAMETER_PATH "./chassis_parameter/national_black.h"
#endif
#ifndef ROBOT_LEAGUE_HERO  // 省赛平衡英雄
#define ROBOT_LEAGUE_HERO false
#else
#define CHASSIS_PARAMETER_PATH "./chassis_parameter/league_hero.h"
#endif
#ifndef ROBOT_NATIONAL_GOLD  // 金色飞贼
#define ROBOT_NATIONAL_GOLD false
#else
#define CHASSIS_PARAMETER_PATH "./chassis_parameter/national_gold.h"
#endif
#ifndef ROBOT_BALANCED_VERSION  // 平衡版
#define ROBOT_BALANCED_VERSION false
#else
#define CHASSIS_PARAMETER_PATH "./chassis_parameter/balanced_version.h"
#endif

#endif  // ROBOT_SWITCH_H
