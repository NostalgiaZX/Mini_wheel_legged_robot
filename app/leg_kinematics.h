/**
 ******************************************************************************
 * @file    leg_kinematics.h
 * @brief   Five-bar(pentagon) leg kinematics. 五连杆(五边形)腿部运动学正逆解
 ******************************************************************************
 */

#ifndef LEG_KINEMATICS_H
#define LEG_KINEMATICS_H

// 五连杆几何参数(单位: m, rad)
// 两个主动电机(前/后)固定在机体上，间距d，对称分布在腿中心线两侧；
// 每个主动电机通过长度l1的主动杆连到一个关节点，两个关节点再各通过长度l2的
// 从动杆连到共同的足端(轮轴)点，构成闭合五边形(机体边+2条主动杆+2条从动杆)。
// TODO: d/l1/l2 为占位值，需按实际腿部结构测量后修改
struct FiveBarGeometry {
  float d = 0.06f;    // 前后主动电机轴间距
  float l1 = 0.075f;  // 主动杆长度(电机轴到关节点)
  float l2 = 0.120f;  // 从动杆长度(关节点到足端)
};

// 腿部虚拟坐标: L0 足端到腿中心线原点的距离(腿长)，phi0 腿摆角
// (以两电机连线中点为原点，竖直向下为phi0=0方向，向前为正)
struct LegVirtualState {
  float L0 = 0;
  float phi0 = 0;
  LegVirtualState() = default;
  LegVirtualState(float L0_, float phi0_) : L0(L0_), phi0(phi0_) {}
};

// 两个主动杆相对机体的角度(theta_front 前电机, theta_back 后电机)
// 角度零点定义: 沿电机连线方向为0，向下转为正(与足端同侧)
struct LegJointAngle {
  float theta_front = 0;
  float theta_back = 0;
  LegJointAngle() = default;
  LegJointAngle(float theta_front_, float theta_back_)
      : theta_front(theta_front_), theta_back(theta_back_) {}
};

// 正解: 已知两电机角度 -> 腿虚拟长度/摆角
// 返回false表示两从动杆圆不相交(几何不可达)，此时输出保持上一次有效值不变
bool LegForwardKinematics(const LegJointAngle& joint,
                          const FiveBarGeometry& geo, LegVirtualState* state);

// 逆解: 已知腿虚拟长度/摆角 -> 两电机目标角度
// 返回false表示目标(L0,phi0)超出腿部可达范围
bool LegInverseKinematics(const LegVirtualState& state,
                          const FiveBarGeometry& geo, LegJointAngle* joint);

#endif  // LEG_KINEMATICS_H
