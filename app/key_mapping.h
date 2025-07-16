#ifndef RM_WHEEL_LEGGED_ROBOT_APP_KEY_MAPPING_H_
#define RM_WHEEL_LEGGED_ROBOT_APP_KEY_MAPPING_H_

#include "base/remote/remote.h"

// 普通键位
// ----------------------------------------------------------------------------
#define KEY_FORWARD KEY_W   // 前
#define KEY_BACKWARD KEY_S  // 后
#define KEY_LEFT KEY_A      // 左
#define KEY_RIGHT KEY_D     // 右

#define KEY_RESET KEY_F  // 复位

#define KEY_TOP KEY_Q        // 变速陀螺
#define KEY_TOP_FIXED KEY_E  // 定速陀螺

#define KEY_STEP KEY_Z  // 磕上台阶
#define KEY_JUMP KEY_C  // 跳跃

#define KEY_DISPLACE KEY_X  // 定心模式

#define KEY_FLY KEY_CTRL     // 飞坡
#define KEY_SLOPE KEY_SHIFT  // 爬坡

#define KEY_ENERGY KEY_V   // 打符
#define KEY_DISTURB KEY_B  // 反符

#define KEY_TALL KEY_R  // 站高

#define KEY_CONFIGURE (KEY_CTRL | KEY_SHIFT)  // 配置键位

// 配置键位(Pressing KEY_CONFIGURE)
// ----------------------------------------------------------------------------
// 自瞄调整配置
#define KEY_PITCH_UP KEY_W
#define KEY_PITCH_DOWN KEY_S
#define KEY_YAW_LEFT KEY_A
#define KEY_YAW_RIGHT KEY_D
#define KEY_CLEAR_AIM_OFFSET KEY_E

// 拨盘预置配置
#define KEY_STIR_CALIBRATION KEY_B

// 跳跃目标配置
#define KEY_CHANGE_TARGET KEY_SHIFT
#define KEY_JUMP_BY_HAND KEY_C
#define KEY_LEFT_JUMP_TARGET KEY_A   // 小跳200mm台阶
#define KEY_RIGHT_JUMP_TARGET KEY_D  // 倒飞坡

// 手动刷新UI
#define KEY_REFRESH_UI KEY_G  // 刷新UI

#endif  // RM_WHEEL_LEGGED_ROBOT_APP_KEY_MAPPING_H_
