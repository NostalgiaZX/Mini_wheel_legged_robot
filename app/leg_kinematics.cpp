/**
 ******************************************************************************
 * @file    leg_kinematics.cpp
 * @brief   Five-bar(pentagon) leg kinematics. 五连杆(五边形)腿部运动学正逆解
 ******************************************************************************
 */

#include "app/leg_kinematics.h"

#include <cmath>

namespace {

struct Point {
  float x, y;
};

// 两个等半径圆的交点(圆1圆2半径均为r)，preferPositiveCross用于在两个交点间
// 选定唯一解: 取使得 cross(c2-c1, p-c1) 符号与preferPositiveCross一致的交点
bool IntersectEqualRadiusCircles(const Point& c1, const Point& c2, float r,
                                 bool prefer_positive_cross, Point* result) {
  float dx = c2.x - c1.x;
  float dy = c2.y - c1.y;
  float dist2 = dx * dx + dy * dy;
  float dist = std::sqrt(dist2);
  if (dist < 1e-6f || dist > 2.f * r) {
    return false;
  }
  float a = dist * 0.5f;
  float h2 = r * r - a * a;
  if (h2 < 0.f) {
    return false;
  }
  float h = std::sqrt(h2);
  float mx = c1.x + dx * 0.5f;
  float my = c1.y + dy * 0.5f;
  // 垂直于c1->c2方向的单位向量
  float ux = -dy / dist;
  float uy = dx / dist;

  Point p1 = {mx + h * ux, my + h * uy};
  Point p2 = {mx - h * ux, my - h * uy};

  // cross(c2-c1, p-c1)
  float cross1 = dx * (p1.y - c1.y) - dy * (p1.x - c1.x);
  bool p1_positive = cross1 > 0.f;

  *result = (p1_positive == prefer_positive_cross) ? p1 : p2;
  return true;
}

}  // namespace

bool LegForwardKinematics(const LegJointAngle& joint,
                          const FiveBarGeometry& geo, LegVirtualState* state) {
  Point p_front = {geo.d * 0.5f, 0.f};
  Point p_back = {-geo.d * 0.5f, 0.f};

  // 关节点: 沿向下(+y)为0方向，向前(+x)为正的角度旋转
  Point joint_front = {p_front.x + geo.l1 * std::sin(joint.theta_front),
                       p_front.y + geo.l1 * std::cos(joint.theta_front)};
  Point joint_back = {p_back.x + geo.l1 * std::sin(joint.theta_back),
                      p_back.y + geo.l1 * std::cos(joint.theta_back)};

  // 足端为两从动杆圆的交点，取远离机体连线(y更大，即更靠下)的一侧:
  // cross(joint_back-joint_front, foot-joint_front) > 0 对应该侧
  // (由IntersectEqualRadiusCircles内部按cross符号选支实现)
  Point foot;
  if (!IntersectEqualRadiusCircles(joint_front, joint_back, geo.l2, true,
                                   &foot)) {
    return false;
  }

  state->L0 = std::sqrt(foot.x * foot.x + foot.y * foot.y);
  state->phi0 = std::atan2(foot.x, foot.y);
  return true;
}

bool LegInverseKinematics(const LegVirtualState& state,
                          const FiveBarGeometry& geo, LegJointAngle* joint) {
  Point foot = {state.L0 * std::sin(state.phi0),
               state.L0 * std::cos(state.phi0)};
  Point p_front = {geo.d * 0.5f, 0.f};
  Point p_back = {-geo.d * 0.5f, 0.f};

  // 每个主动电机的关节点: 以(电机轴, 足端)为两焦点的二连杆逆解(2圆交点)
  // 关节朝外侧弯曲: 前电机关节取cross(foot-p,joint-p)<0一侧,
  // 后电机关节取cross(foot-p,joint-p)>0一侧(两腿杆件向两侧张开)
  auto SolveJoint = [](const Point& p, const Point& foot, float l1, float l2,
                      bool prefer_positive_cross, Point* joint_pt) -> bool {
    float dx = foot.x - p.x;
    float dy = foot.y - p.y;
    float dist2 = dx * dx + dy * dy;
    float dist = std::sqrt(dist2);
    if (dist < 1e-6f || dist > l1 + l2 || dist < std::fabs(l1 - l2)) {
      return false;
    }
    // 圆1: 中心p 半径l1; 圆2: 中心foot 半径l2
    float a = (dist2 + l1 * l1 - l2 * l2) / (2.f * dist);
    float h2 = l1 * l1 - a * a;
    if (h2 < 0.f) {
      return false;
    }
    float h = std::sqrt(h2);
    float mx = p.x + dx * a / dist;
    float my = p.y + dy * a / dist;
    float ux = -dy / dist;
    float uy = dx / dist;
    Point c1 = {mx + h * ux, my + h * uy};
    Point c2 = {mx - h * ux, my - h * uy};
    float cross1 = dx * (c1.y - p.y) - dy * (c1.x - p.x);
    bool c1_positive = cross1 > 0.f;
    *joint_pt = (c1_positive == prefer_positive_cross) ? c1 : c2;
    return true;
  };

  Point joint_front, joint_back;
  if (!SolveJoint(p_front, foot, geo.l1, geo.l2, false, &joint_front)) {
    return false;
  }
  if (!SolveJoint(p_back, foot, geo.l1, geo.l2, true, &joint_back)) {
    return false;
  }

  joint->theta_front =
      std::atan2(joint_front.x - p_front.x, joint_front.y - p_front.y);
  joint->theta_back =
      std::atan2(joint_back.x - p_back.x, joint_back.y - p_back.y);
  return true;
}
