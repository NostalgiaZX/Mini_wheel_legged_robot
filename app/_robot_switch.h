#ifndef ROBOT_SWITCH_H
#define ROBOT_SWITCH_H

// --- [BEGIN] switch your robot manually [BEGIN] ---
// 保留原机器人型号开关, 仅用于选择IMU安装方向与零漂参数
//      ROBOT_BALANCED_VERSION  平衡版
//      ROBOT_NATIONAL_SILVER   银翼杀手
//      ROBOT_NATIONAL_BLACK    黑武士
//      ROBOT_NATIONAL_GOLD     金色飞贼
#define ROBOT_NATIONAL_GOLD true
// ----- [END] switch your robot manually [END] -----

#ifndef ROBOT_BALANCED_VERSION  // 平衡版
#define ROBOT_BALANCED_VERSION false
#endif
#ifndef ROBOT_NATIONAL_SILVER  // 银翼杀手
#define ROBOT_NATIONAL_SILVER false
#endif
#ifndef ROBOT_NATIONAL_BLACK  // 黑武士
#define ROBOT_NATIONAL_BLACK false
#endif
#ifndef ROBOT_NATIONAL_GOLD  // 金色飞贼
#define ROBOT_NATIONAL_GOLD false
#endif

#endif  // ROBOT_SWITCH_H
