#ifndef WHEEL_LEGGED_CHASSIS_H
#define WHEEL_LEGGED_CHASSIS_H

#include <array>
#include <cmath>
#include <queue>
#include "app/_robot_switch.h"
#include "app/chassis_utility/spin.h"
#include "app/chassis_utility/edge.h"
#include "app/imu_monitor.h"
#include "app/rtt_view.h"
#include "base/cap_comm/cap_comm.h"
#include "base/common/math.h"
#include "base/common/pid.h"
#include "base/motor/motor.h"
#include "base/referee_comm/referee_comm.h"
#include "base/tof_comm/tof_comm.h"
#include "app/chassis_utility/edge.h"


class WheelLeggedChassis {
  friend class SeggerRtt;
  friend class Spin;
  friend class Edge;

 public:
  float d_l, d_r, c_l, c_r;
  struct Parameter {
    float g;

    float R_w;
    float R_l;
    float l_c;

    float m_b;
    float m_l;
    float m_w;

    struct LegParameter {
      float A;
      float B;
      float gamma;
    } leg;

    struct SpringParameter {
      float a;
      float b;
      float c;
      float d;
      float z;
    } spring;
  };
  enum class SpringType { NO_SPRING, MPA9, MPA12, MPA15, MPA15_GOLD, MPA15_NEW_LEG};
  enum class Displacement { NO_CONTROL, CONTROL };
  enum class AppliedForceSource { MEASURED_CURRENT, CONTROL_TARGET };
  using SpinMode = ::SpinMode;  // 向后兼容：使用 spin.h 中的全局 SpinMode
  enum class SlopeMode { OFF, ON };
  enum class FlyMode { OFF, ON };
  enum class StartupState {
    ZERO_CALIBRATION,  // Calibrate the zero points of joint motors under the
                       // longest leg length
    ROTATE,  // For hip with slip ring, put the leg behind the body first. Saves
             // energy when starting up
    ADJUST_LEG_ANGLE,  // Control joint motors to make the legs perpendicular to
                       // the body
    ADJUST_LEG_ANGLE_ROTATE,
    STARTUP_FINISHED,  // The robot is no longer lying on its knees and the
                       // complete controller will take over control
    PITCH_RECOVERED,
    PITCH_OVERTURNED_BACK_ROTATE_LEG,
    PITCH_OVERTURNED_BACK_TURN_BODY,
    PITCH_OVERTURNED_FRONT_ROTATE_LEG,
    PITCH_OVERTURNED_FRONT_TURN_BODY,
    PITCH_BACK_AND_RIGHT_ON_GROUND_ROTATE_LEG,
    PITCH_BACK_AND_RIGHT_ON_GROUND_TURN_BODY,
    PITCH_BACK_AND_LEFT_ON_GROUND_ROTATE_LEG,
    PITCH_BACK_AND_LEFT_ON_GROUND_TURN_BODY,
    PITCH_FRONT_AND_RIGHT_ON_GROUND_ROTATE_LEG,
    PITCH_FRONT_AND_RIGHT_ON_GROUND_TURN_BODY,
    PITCH_FRONT_AND_LEFT_ON_GROUND_ROTATE_LEG,
    PITCH_FRONT_AND_LEFT_ON_GROUND_TURN_BODY
  };
  bool motor_reset = false;
  bool zero_calibrated = false;
  uint16_t zero_calibrated_count = 0;

  enum class StopState { SQUAT, ROTATE, EXTEND, FINISHED };
  enum class RaceMode { OFF, ON } race_mode_ = RaceMode::OFF;
  enum class TallMode { OFF, ON };

  enum class JumpTarget {
    STEP300,
    STEP200,
    SLOPE,
    JUMP_STAIR,
    DOUBLE_STEP,
    BY_HAND
  };  // 跳台阶 or 倒飞坡

  struct JointMotorOffset {
    float hip_l;
    float hip_r;
    float knee_l;
    float knee_r;
  };
  struct JointMotorZeroCalibration {
    float hip_l = 0;
    float hip_r = 0;
    float knee_l = 0;
    float knee_r = 0;
  };
  struct MechanicalDesign {
    SpringType spring_type;
    JointMotorOffset joint_motor_offset;
  };

  WheelLeggedChassis(MechanicalDesign mechanical_design, Motor* wheel_l,
                     Motor* wheel_r, Motor* hip_l, Motor* hip_r, Motor* knee_l,
                     Motor* knee_r, IMU* body_imu, CapComm* cap_comm,
                     TOFComm* tof_comm, RefereeComm* referee_comm);

  // Robot power on initialization / STOP mode handle
  void Initialize();
  void ResetControlVector();

  void Handle();

  void AddLegLength(float);  // Function setting the height of the body
  enum class LegLengthPreset { DEFAULT, LOWEST, HIGHEST, TOP };
  void SetLegLength(LegLengthPreset);  // Setting the height of the body
  void OscillationSquat(float, float, float);
  void SetTarget(float, float, float);  // Set chassis kinematics target

  // Chassis Mode setting functions
  // 统一退出所有特殊模式，恢复到正常平衡状态
  void ForceNormal() {
    spin_.set_mode(SpinMode::OFF);
    slope_mode_ = SlopeMode::OFF;
    fly_mode_ = FlyMode::OFF;
    displacement_mode_ = Displacement::NO_CONTROL;
    tall_mode_ = TallMode::OFF;
    chassis_mode_ = ChassisMode::NORMAL;
  }
  void StepStart() {
    if (chassis_mode_ == ChassisMode::NORMAL) {
      step_ready_count_=0;
      chassis_mode_ = ChassisMode::STEP_READY_200;
      leg_length_controller_.reset();
    }
  }
  void Step50Start() {
    if (chassis_mode_ == ChassisMode::NORMAL) {
      chassis_mode_ = ChassisMode::STEP_50;
      edge_.detect_on();
    }
  }
  void JumpStart() {
    if (chassis_mode_ == ChassisMode::NORMAL) {
      chassis_mode_ = ChassisMode::JUMP_READY;
      tof_data_.reset_flag = true;
    }
  }
  void JumpStart_Hand() {
    if (chassis_mode_ == ChassisMode::NORMAL) {
      chassis_mode_ = ChassisMode::JUMP_READY_HAND;
    }
  }

  void CrawlStart() {
    if (chassis_mode_ == ChassisMode::NORMAL) {
      chassis_mode_ = ChassisMode::CRAWL;
    }
  }

  void SquatStart() {
    if (chassis_mode_ == ChassisMode::NORMAL) {
      chassis_mode_ = ChassisMode::SQUAT;
    }
  }

  void SetJumpTarget(JumpTarget target) { jump_target_ = target; }
  JumpTarget GetJumpTarget() { return jump_target_; }

  void SetSlopeMode(SlopeMode mode) {
    if (mode!=slope_mode_) {
      step_ready_count_=0;
    }
    slope_mode_ = mode;
  }

  void SetDisplacementMode(Displacement mode) { displacement_mode_ = mode; }

  void SetFlyMode(FlyMode mode) { fly_mode_ = mode; }
  FlyMode GetFlyMode() { return fly_mode_; }

  // 小陀螺子模式设置（纯状态，不改变 chassis_mode_）
  void SetSpinMode(SpinMode mode) { spin_.set_mode(mode); }
  SpinMode GetSpinMode() const { return spin_.get_mode(); }

  // 开启小陀螺
  void SpinOn(SpinMode mode = SpinMode::NORMAL) {
    if (chassis_mode_ == ChassisMode::NORMAL) {
          chassis_mode_ = ChassisMode::SPIN;
    spin_.set_mode(mode);
    }
  }
  // 退出小陀螺（保留 slope/fly/displacement/tall 等其他状态）
  void SpinOff() {
    if (chassis_mode_ == ChassisMode::SPIN) {
      chassis_mode_ = ChassisMode::NORMAL;
      spin_.set_mode(SpinMode::OFF);
    }
  }
  void SetSpinVariables(float w, float gimbal_chassis_angle, float v,
                        float v_angle) {
    spin_.set_param(w, v, v_angle, gimbal_chassis_angle);
  }

  // 状态向量 x
  // Refer to the documents for positive directions
  struct StateVector {
    float s;             // Chassis displacement
    float s_dot;         // Chassis velocity
    float phi;           // YAW axis angle
    float phi_dot;       // YAW axis angular velocity
    float theta_ll;      // Left leg angle
    float theta_ll_dot;  // Left leg angular velocity
    float theta_lr;      // Right leg angle
    float theta_lr_dot;  // Right leg angular velocity
    float theta_b;       // Body angle
    float theta_b_dot;   // Body angular velocity
  };

  struct StateDotVector {
    float s_dot;          // Chassis velocity
    float s_ddot;         // Chassis acceleration
    float phi_dot;        // YAW axis angular velocity
    float phi_ddot;       // YAW axis angular acceleration
    float theta_ll_dot;   // Left leg angular velocity
    float theta_ll_ddot;  // Left leg angular acceleration
    float theta_lr_dot;   // Right leg angular velocity
    float theta_lr_ddot;  // Right leg angular acceleration
    float theta_b_dot;    // Body angular velocity
    float theta_b_ddot;   // Body angular acceleration
  };

  struct ControlVector {
    float T_hl;  // Virtual torque of left hip
    float T_hr;  // Virtual torque of right hip
    float T_wl;  // Torque of left wheel
    float T_wr;  // Torque of right wheel
  };

  struct VirtualVector {
    float F;    // Virtual support force
    float T_h;  // Virtual torque of hip
  };

  struct LegState {
    float psi;      // Roll axis angle (rad)
    float psi_dot;  // Roll axis angular velocity (rad/s)
    float l_l;      // Length of left leg
    float l_r;      // Length of right leg
    float height;   // Height of the body (from the longer leg)

    float l_l_dot;
    float l_r_dot;
    float l_l_ddot;
    float l_r_ddot;

    float phi_1_l;
    float phi_1_r;

    // Angle between thigh and the connection between hip and wheel
    float phi_2_l;
    float phi_2_r;

    float phi_2_l_dot;
    float phi_2_r_dot;
  };

  struct MotorTorque {
    float hip_left;
    float hip_right;
    float knee_left;
    float knee_right;
    float wheel_left;
    float wheel_right;
  };

  struct ChassisKinematics {
    float velocity;      // m/s
    float yaw_velocity;  // rad/s
    float delta_yaw;     // rad
  };

  struct PredictState {
    float wheel_speed_l;
    float wheel_speed_r;
  };

  struct DataFusionObserver {
    float F[4] = {1.f, 1e-3, 0.f, 1.f};
    float B[2] = {0};
    float H[4] = {1, 0, 0, 1};
    float Q[4] = {1.f, 0, 0, 1.f};
    float R[4] = {1e2, 0, 0, 1};
    float K[4] = {0.0100, 0.0010, 0, 0.6180};
    float x0[2] = {0, 0};
    KalmanFilter kf = KalmanFilter(2, 1, 2, F, B, H, Q, R, x0);
    float calc_s_dot(float velocity, float accel, float force);
  };

  struct ModelAdapt {
    float k = 0.3f; // TODO 调数值
    float wheel_speed_actual_l, wheel_speed_actual_r;
    float T_wl_compensate, T_wr_compensate;
  };

  enum class ChassisMode {
    NORMAL,  // Normal mode, whole robot model control

    STEP_READY_200,  // Extend legs
    STEP_READY_150,
    STEP_50,
    STEP_ANGLE,    // leg lift back
    STEP_LENGTH,   // shorten the leg length
    STEP_RECOVER,  // adjust leg angle
    JUMP_READY,    // Squat down, ready to jump
    JUMP_JUMP,     // Jumping
    JUMP_HOLD,     // Hold its legs in the air
    JUMP_LAND,     // Extend its leg to
    JUMP_BRAKE,
    JUMP_READY_HAND,  // jump by hand
    SPIN,             // 小陀螺，子模式见 SpinMode
    CRAWL,  // Two Wheels Mode (keep stable, save energy or quickly recover)
    SQUAT,
  };

  enum class WorkMode { STOP, WORKING };

  struct KinematicLimits {  // limit directly apply on kinematic reference
    float velocity_max;
    float acceleration_max;
    float yaw_velocity_max;
  };

  StateVector x() { return x_; }
  LegState l() { return l_; }
  VirtualVector leftExternalForce() const { return v_l_ext_; }
  VirtualVector rightExternalForce() const { return v_r_ext_; }
  // ChassisMode StepClassificaiton() {

  // }
  void SetChassisState(ChassisMode chassis_state) {
    chassis_mode_ = chassis_state;
  }
  void Stop() { work_mode_ = WorkMode::STOP; }
  void Working() { work_mode_ = WorkMode::WORKING; }
  ChassisMode GetChassisState() const { return chassis_mode_; }
  StartupState GetStartupState() const { return startup_state_; }
  WorkMode GetWorkMode() const { return work_mode_; }
  SlopeMode GetSlopeMode() const { return slope_mode_; }
  void SetTallMode(TallMode mode) { tall_mode_ = mode; }
  TallMode GetTallMode() const { return tall_mode_; }

  void SetAppliedForceSource(AppliedForceSource src) { f_app_source_ = src; }
  AppliedForceSource GetAppliedForceSource() const { return f_app_source_; }

  bool IsWideRangeStartupState() const;
  bool IsChassisForceFrontState() const;
  bool IsChassisForceBackState() const;
  bool IsLeftLegInterfereState() const;
  bool IsRightLegInterfereState() const;
  bool IsLegPossiblyInterfereWithGimbal() const;

  // 键鼠挡位切换判断
  bool IfSlopeReady() {
    return fabs(x_.phi_dot) < 5.f && chassis_mode_ == ChassisMode::NORMAL &&
           fly_mode_ == FlyMode::OFF;
  }

  bool IfFlyReady() {
    return fabs(x_.phi_dot) < 5.f && chassis_mode_ == ChassisMode::NORMAL &&
           slope_mode_ == SlopeMode::OFF;
  }

  bool IfStepReady() {
    return fabs(x_.phi_dot) < 5.f && chassis_mode_ == ChassisMode::NORMAL &&
           fly_mode_ == FlyMode::OFF && slope_mode_ == SlopeMode::OFF;
  }

  bool IfJumpReady() {
    return fabs(x_.phi_dot) < 5.f && chassis_mode_ == ChassisMode::NORMAL &&
           fly_mode_ == FlyMode::OFF && slope_mode_ == SlopeMode::OFF;
  }

  bool IfTallReady() {
    return fabs(x_.phi_dot) < 5.f && chassis_mode_ == ChassisMode::NORMAL &&
           fly_mode_ == FlyMode::OFF && slope_mode_ == SlopeMode::OFF &&
           fabs(x_.s_dot) < 1.f;
  }

  bool IfDispReady() {
    return fabs(x_.phi_dot) < 5.f && chassis_mode_ == ChassisMode::NORMAL &&
           fly_mode_ == FlyMode::OFF && slope_mode_ == SlopeMode::OFF;
  }

  bool AllMotorsConnected() const;  // Check if all motors are connected
  bool all_motor_connection_;
  KinematicLimits KinematicLimit() { return kinematic_limit_; }

 private:
  enum class SupportForceMode { STARTUP, NORMAL };

  void MotorOffset();    // Absolute encoder offset
  void ZeroCalibrate();  // Calibrate zero points of joint motors
  void MotorReset();     // Reset the motor angle before calibration
  void Observer();       // Function converting from sensor feedback to state
  void Reference();      // Calculate x_d vector (dispatch to per-mode refs)
  // Reference 分派子函数：各自只负责写自己那部分 x_d_ / l_d_ 字段，
  void ReferenceLocomotion();  // 基础平移 + 平衡目标
  void ReferenceStep();        // 台阶目标
  void ReferenceJump();        // 跳跃目标: 姿态 / 目标距离 / 空中落地姿态
  void ReferenceLegLength();   // 腿长选择 (含 stop / 恢复 / incline 腿长)
  void Controller();     // Function calculating torques of all motors
  void StartupController();  // Rotate the legs to lift the knee off the ground
  void StopController();     // 缓停控制器 三档时保护腿
  void CrawlController();    // 缓冲能量危险时切两轮车模式
  void LocomotionController();               // locomotion controller
  void HipTorqueCompensation();              // 两条腿的角度差的力矩补偿
  void SupportForce(SupportForceMode mode);  // 计算虚拟支持力
  void VirtualModelControl();  // 将转矩和虚拟支持力映射到关节电机力矩
  void ExternalVirtualForce();

  void SetMotorTorque();  // 设置"最终"发送给电机的力矩
  void Predictor();  // Calculate the predicted changing rate of state vector
                     // according to the state space equation
  void WheelTorqueCompensation();  // Wheel torque closed loop control
  void GroundSupportForce();       // Calculate the support force of the ground
  bool IfRotateNeeded() const;
  void StartupFSM();               // Startup finite state machine
  void JumpFSM();                  // Jump finite state machine
  void StopFSM();                  // Stop finite state machine
  // chassis_mode_ 归类判定，供 Reference() 单分派使用
  bool IsStepMode() const {
    return chassis_mode_ == ChassisMode::STEP_READY_200 ||
           chassis_mode_ == ChassisMode::STEP_READY_150 ||
           chassis_mode_ == ChassisMode::STEP_ANGLE ||
           chassis_mode_ == ChassisMode::STEP_LENGTH ||
           chassis_mode_ == ChassisMode::STEP_RECOVER;
  }
  bool IsJumpMode() const {
    return chassis_mode_ == ChassisMode::JUMP_READY ||
           chassis_mode_ == ChassisMode::JUMP_JUMP ||
           chassis_mode_ == ChassisMode::JUMP_HOLD ||
           chassis_mode_ == ChassisMode::JUMP_LAND ||
           chassis_mode_ == ChassisMode::JUMP_BRAKE ||
           chassis_mode_ == ChassisMode::JUMP_READY_HAND;
  }
  void CalculateKinematicLimit();  // Function calculating chassis speed,
                                   // yaw speed and acceleration limit according
                                   // to reference power limit and estimated
                                   // chassis power

  // Virtual model control: leg Jacobian is fully unrolled inside
  // VirtualModelControl(); see docs/vmc_3x3_static_folding_report.md.

  float Phi1ToLegLength(float);            // phi_1 to leg length calculator
  float Phi1ToLegLengthDot(float, float);  // phi_1_dot to leg length dot
                                           // calculator
  float Phi2ToLegLength(float);            // phi_2 to leg length calculator
  float Phi2ToLegLengthDot(float, float);  // phi_2_dot to leg length dot
                                           // calculator
  float LegLengthToPhi2(float);
  float LegLengthToPhi2Dot(float, float);

  static float ReferenceLegAngle(float);

  static float BodyAcceleration(
      float, float, float, float, float,
      float);  // Calculate the x-axis acceleration of the body

  float SpringEquivalentForce(
      float) const;  // Calculate the equivalent force the spring compensated

  float WheelTorqueEquivalentForce(
      float, float);  // Calculate the equivalent force of the wheel torque

  // multi-pose recover
  bool IfRotateNeededWhenPitchBack() const;
  bool IfRotateNeededWhenPitchFront() const;
  bool IfRotateNeededWhenPitchBackLeftOnGround() const;
  bool IfRotateNeededWhenPitchBackRightOnGround() const;
  bool IfRotateNeededWhenPitchFrontLeftOnGround() const;
  bool IfRotateNeededWhenPitchFrontRightOnGround() const;
  void TurnOverReset();
  void RotateLegReset();
  float TurnRoll();
  float TurnPitch();
  float RotateLeftLeg(const float& rotate_speed) const;
  float RotateRightLeg(const float& rotate_speed) const;

  const SpringType spring_type_;

  WorkMode work_mode_, last_work_mode_;

  ChassisMode chassis_mode_;

  StopState stop_state_;

  Displacement displacement_mode_;

  FlyMode fly_mode_;

  SlopeMode slope_mode_;

  TallMode tall_mode_ = TallMode::OFF;

  AppliedForceSource f_app_source_ = AppliedForceSource::CONTROL_TARGET;

  Spin spin_;

  DataFusionObserver data_fusion_observer_;

  ChassisKinematics feedback_, reference_;

  PredictState predictor_;

  ModelAdapt model_adapt_;

  KinematicLimits kinematic_limit_;

  StateVector x_;  // Feedback state vector
  float theta_ll_abs_,
      theta_lr_abs_;  // use absolute body angle to calculate, for recovery
  float s_ddot_;
  float theta_ll_ddot_, theta_lr_ddot_;
  float a_x_imu_ = 0.f;  // Acceleration of the body read from IMU
  float a_x_wheel_;      // Acceleration of the body calculated from wheel
                         // motor feedback
  float a_z_ = 0.f;
  StateVector x_d_;       // Reference state vector
  StateVector x_hat_;     // Predicted state vector
  StateDotVector x_dot_;  // Predicted first derivative of state vector
  ControlVector u_;       // Control Vector
  VirtualVector v_l_;     // Feedback virtual support force and torque of hip
  VirtualVector v_r_;     // Feedback virtual support force and torque of hip
  VirtualVector v_l_ext_;  // 左腿外部广义力估计 (径向力 N / 摆杆扭矩 N·m), 见 ExternalVirtualForce()
  VirtualVector v_r_ext_;  // 右腿外部广义力估计 (径向力 N / 摆杆扭矩 N·m), 见 ExternalVirtualForce()

  struct MomentumObserver {
    float m_inertia = 0.f;   // 惯量等效质量 m_w + m_l/4 (kg), 构造时由整车参数赋值
    float m_grav = 0.f;      // 重力等效质量 m_w + m_l/2 (kg), 构造时由整车参数赋值
    float m_wheel = 0.f;     // 轮质量 m_w (kg), 用于摆动通道末端点质量惯量 m_w*l^2
    float k_o_F = 30.f;      // 径向力通道观测增益 (rad/s), 即估计带宽
    float k_o_Th = 30.f;     // 摆动扭矩通道观测增益 (rad/s)
    float integral_F = 0.f;  // 径向通道积分项 ∫(F_app + coriolis−gravity + r) dt
    float integral_Th = 0.f; // 摆动通道积分项
    float bias_F = 0.f;      // 径向通道自动纠偏偏置估计 (N)
    float bias_Th = 0.f;     // 摆动通道自动纠偏偏置估计 (N·m)
    bool initialized = false;
    void reset() {
      integral_F = integral_Th = 0.f;
      initialized = false;
      // 注: bias_ 不在此清零, 跨起身/模式切换保留已学到的偏置
    }
  } momentum_observer_l_, momentum_observer_r_;
  void UpdateMomentumObserver(MomentumObserver& obs,
                              const VirtualVector& v_applied,
                              VirtualVector& v_ext, float l, float l_dot,
                              float theta, float theta_dot,
                              bool allow_bias_update, float dt);
  LegState l_;            // Feedback leg state
  LegState l_d_;          // Reference leg state
  float target_height_;   // User target leg length
  float ground_factor_;   // Ground factor
  float ground_factor_l_;
  float ground_factor_r_;

  const Parameter p_;  // Robot parameters

  // Physical limit of the robot
  const struct Limit {
#if ROBOT_NATIONAL_SILVER || ROBOT_NATIONAL_GOLD || ROBOT_LEAGUE_HERO
    float leg_length_min = 0.11f;
    float leg_length_max = 0.338f;
#elif ROBOT_NATIONAL_BLACK
    float leg_length_min = 0.11f;
    float leg_length_max = 0.338f;
#endif

    float velocity_max = 3.f;
    float velocity_max_normal = 2.6f;
    float velocity_max_economy = 1.0f;
    float velocity_max_displacement = 1.0f;
    float velocity_max_fly = 2.0f;
    float velocity_max_slope = 2.2f;
    float velocity_max_jump_step300 = 3.f;
    float velocity_max_jump_step200 = 2.5f;
    float velocity_max_jump_slope = 2.4f;
    float velocity_max_jump_stair = 2.4f;
    float velocity_max_step = 1.5f;
    float velocity_max_double_step = 2.0f;
    float velocity_max_50mm = 1.8f;

    float acceleration_max = 1.6f;
    float acceleration_max_normal = 1.3f;
    float acceleration_max_economy = 0.8f;
    float acceleration_max_displacement = 0.8f;
    float acceleration_max_fly = 1.3f;
    float acceleration_max_slope = 0.8f;
    float acceleration_max_jump_step300 = 1.6f;
    float acceleration_max_jump_step200 = 1.3f;  // TODO:
    float acceleration_max_jump_slope = 1.4f;
    float acceleration_max_jump_stair = 2.f;
    float acceleration_max_double_step = 1.3f;
    float acceleration_max_50mm = 1.6f;

    float motor_max_speed = 50;  // rad/s

  } kLimit_;

  MotorTorque motor_torque_;

  // Virtual support forces
  float F_v_l_, F_v_r_;

  // Support force of the ground
  float F_N_l_, F_N_r_, F_N_;

  Motor *wheel_l_, *wheel_r_;
  Motor *hip_l_, *hip_r_, *knee_l_, *knee_r_;

  CapComm* cap_comm_;
  RefereeComm* referee_comm_;
  TOFComm* tof_comm_;

  Edge edge_;

  // The results of these PIDs contribute to the support force
  //PID leg_length_controller_balanced_= PID(0.7e3, 0, 1.6e5, 0, 100, 0.2);
  PID leg_length_controller_balanced_= PID(1.0e3, 0, 1.67e5, 0, 150, 0.2);
  PID leg_length_controller_balanced_l_= PID(1.0e3, 0, 1.67e5, 0, 150, 0.2);
  PID leg_length_controller_balanced_r_= PID(1.0e3, 0, 1.67e5, 0, 150, 0.2);
  PID leg_length_controller_fortress_= PID(0.8e3, 0, 1.3e5, 0, 150, 0.2);
  PID leg_length_controller_brake_= PID(0.8e3, 0, 1.5e5, 0, 150, 0.2);
  PID leg_length_controller_ = PID(1.0e3, 0, 1.0e5, 0, 150, 0.2);
  PID leg_length_controller_l_ = PID(1.5e3, 0, 1e5, 0, 300, 0.05);
  PID leg_length_controller_r_ = PID(1.5e3, 0, 1e5, 0, 300, 0.05);
  PID leg_length_controller_l_jump_ = PID(1.0e3, 10, 1e5, 4, 300, 0.2);
  PID leg_length_controller_r_jump_ = PID(1.0e3, 10, 1e5, 4, 300, 0.2);
  PID leg_length_controller_l_land_ = PID(0.8e3, 0, 1e5, 0, 150, 0.05);
  PID leg_length_controller_r_land_ = PID(0.8e3, 0, 1e5, 0, 150, 0.05);
  PID roll_position_controller_ = PID(80, 0, 80, 0, 10, 0.1);
  PID roll_velocity_controller_ = PID(40, 0, 0, 0, 100);

  // TODO: 调参
  PID crawl_wheel_left_controller_ = PID(0.18f, 0, 0, 0, 4, 0.1f);
  PID crawl_wheel_right_controller_ = PID(0.18f, 0, 0, 0, 4, 0.1f);
  PID crawl_hip_left_controller_ = PID(18.f, 0.f, 1e4f, 0.f, 30.f, 0.1f);
  PID crawl_hip_right_controller_ = PID(18.f, 0.f, 1e4f, 0.f, 30.f, 0.1f);

 private:
  IMU* body_imu_;


  // ******************** Initialization ********************
  // BATTERY SIDE ON THE GROUND
  // Hip motor rotation angle when the robot is laid down
  // For motor initialization
  // Unit: Degree
  const float kLaidDownHipPosition = -73.f + 5.4f;

  // The angle between thigh and the connection between hip and wheel when
  // the leg is released
  const float kLaidDownKneePosition = 126.f + 5.4f;
  // ******************** Initialization ********************

  // ******************** Startup ********************
  StartupState startup_state_;

  const float kStartupHipAngle =
      -(-kLaidDownHipPosition + kLaidDownKneePosition) / 2.0f;
  const float kStartupKneeAngle =
      (-kLaidDownHipPosition + kLaidDownKneePosition) / 2.0f;

  const float kStartupThreshold = 5.0f;
  const float kAdjustLegBlockForce = 220.f;
  const float kRotateBlockTorque = 18.f;
  const float kAdjustLegRotateTarget = math::deg2rad(-120.f);
  const float kAdjustLegRotatedTol = math::deg2rad(15.f);
  // ******************** Startup ********************

  // ******************** Crawl **********************
  // manual or auto
  bool auto_crawl_ = false;
  // ******************** Crawl *********************

  // ******************** Stop ***********************
  const uint16_t kStopTime = 800;
  uint16_t stop_time_count_ = 0;
  uint16_t extend_start_tick_ = 0;
  float extend_start_leg_length_ = 0;
  // ******************** Stop ***********************

  // The leg will fully recover when the angle of the body is above this value
  const float kStartRecoveryAngle = math::deg2rad(7.f);
  const float kFullRecoveryAngle = math::deg2rad(18.f);
#if ROBOT_NATIONAL_SILVER
  const float kRollAngleOffset = 0.55f;
  const float kPitchAngleOffset = 1.32f;
#elif ROBOT_NATIONAL_BLACK
  const float kRollAngleOffset = 0.f;
  const float kPitchAngleOffset = 0.f;
#elif ROBOT_LEAGUE_HERO
  const float kRollAngleOffset = 0.f;
#elif ROBOT_NATIONAL_GOLD
  const float kRollAngleOffset = -1.03f;
  const float kPitchAngleOffset = 0.f;
#endif

  // Joint motor encoder zero position offset
  // Unit: Degree
  // (Theoretical motor position when the leg is extended in front of the body)
  // - (Actual measured motor_data.angle when the leg is extended in front of
  // the body)
  const JointMotorOffset joint_motor_offset_;
  JointMotorZeroCalibration joint_motor_zero_calibration_;

  // Terrain crossing: Step and jump
  bool step_flag_ = false;
  uint16_t step_ready_count_ = 0;
  const uint16_t kStepReadyTime = 500;
  const uint16_t kStepReadyShorterTime = 300;
  uint16_t step_sample_count_ = 0;
  const uint16_t kStepSampleTime = 100;
  uint16_t step_angle_count_ = 0;
  const uint16_t kStepAngleTime = 50;
  uint16_t step_length_count_ = 0;
  const uint16_t kStepLengthTime = 100;
  uint16_t jump_hold_count_ = 0;
  const uint16_t kJumpHoldShorterTime = 220;
  const uint16_t kJumpDoubleStepHoldTime = 220;
  const uint16_t kJumpStairHoldTime = 320;
  const uint16_t kJumpHoldTime = 280;
  uint16_t jump_land_count_ = 0;
  const uint16_t kJumpLandTime = 0;
  uint16_t jump_brake_count_ = 0;
  const uint16_t kJumpBrakeTime = 220;
  uint16_t crawl_count_ = 0;
  uint16_t crawl_cd_count_ = 0;
  const uint16_t kCrawlTime = 300;
  const uint16_t kCrawlCDTime = 500;
  uint16_t squat_count_ = 0;
  const uint16_t kSquatTime = 10;

  float jump_target_distance_;
  const float kJumpTime = 0.39f;
  const float kStepTime = 0.4f;

  JumpTarget jump_target_ = JumpTarget::STEP300;

 public:
  // tof data processing in Observer()
  struct TofData {
    // true when tof data need to be reset
    bool reset_flag = false;
    bool tof_left_working_flag = true;
    bool tof_right_working_flag = true;
    bool data_available_flag = false;
    // 单位 m
    float left_dis;    // 左侧tof测距
    float right_dis;   // 右侧tof测距
    float error_dis;   // 左右tof测距差值
    float center_dis;  // 底盘中心距离
    float closet_dis;
    uint8_t left_reject_count = 0;
    uint8_t right_reject_count = 0;
    bool left_data_available_flag = false;
    bool right_data_available_flag = false;
    // filter
    LowPassFilter closest_dis_filter{0.88};
    float tolerate_k = 1.1f;  // 变化率系数
    float tof_distance_maximum = 3.0f;  // tof测距最大值，超过这个值认为tof失效
    float tof_error_distance = 3.0f; //VL53L4CX检测到的距离误差较大时，认为tof失效时返回的数据
    float tof_error_distance_min = 0.4f; // tof测距最小值，低于此值不会触发跳跃
    float tof_max_difference = 0.4f;
    // 单位 度
    float angle;  // 台阶法向与底盘前进方向的夹角

    struct {
      const float delta_yaw = 17.f;  // 云台与底盘的角度差
    } jump_abort_threshold;

    // 单位 m
#if ROBOT_LEAGUE_HERO
    const float tof_spacing = 0.175f;  // tof间距，单位m
    const float wheel_base = 0.475f;   // 轮距，单位m
    // tof测量的距离加offset等于底盘中心的距离
    // 单位 m
    const float tof_offset = 0.225f;   // tof离车中心的距离(靠前)
    const float left_offset = 0.017f;  // 左tof偏小
    const float right_offset = 0.02f;  // 右tof偏小
#elif ROBOT_NATIONAL_SILVER
    const float tof_spacing = 0.175f;  // tof间距，单位m
    const float wheel_base = 0.475f;   // 轮距，单位m
    // tof测量的距离加offset等于底盘中心的距离
    // 单位 m
    const float tof_offset = 0.225f;   // tof离车中心的距离(靠前)
    const float left_offset = 0.017f;  // 左tof偏小
    const float right_offset = 0.02f;  // 右tof偏小
#elif ROBOT_NATIONAL_BLACK
    const float tof_spacing = 0.175f;  // tof间距，单位m
    const float wheel_base = 0.475f;   // 轮距，单位m
    // tof测量的距离加offset等于底盘中心的距离
    // 单位 m
    const float tof_offset = 0.225f;    // tof离车中心的距离(靠前)
    const float left_offset = 0.019f;   // 左tof偏小
    const float right_offset = 0.016f;  // 右tof偏小
#elif ROBOT_NATIONAL_GOLD
    const float tof_spacing = 0.175f;  // tof间距，单位m
    const float wheel_base = 0.475f;   // 轮距，单位m
    // tof测量的距离加offset等于底盘中心的距离
    // 单位 m
    const float tof_offset = 0.225f;    // tof离车中心的距离(靠前)
    const float left_offset = 0.01f;    // 左tof偏小
    const float right_offset = 0.01f;  // 右tof偏小
#endif

    struct TofKalmanFilterData {
      float left_dis_;
      float right_dis_;
      float differ_dis;
      float center_dis_;
      // 离线卡尔曼滤波权重: TOF 观测值在加权求和中的占比。
      // 越大越信任 TOF 观测, 越小越信任轮速预测。
      float meas_weight = 0.08f;
      void kalman_handle(float left_dis, float right_dis, float s_dot,
                         bool correction);
    } tof_kalman_filter_data;
    struct RData {
      float theta_0;
#if ROBOT_NATIONAL_SILVER
      float theta_tof = math::deg2rad(0.5f);
#elif ROBOT_NATIONAL_BLACK
      float theta_tof = math::deg2rad(0.f);
#elif ROBOT_NATIONAL_GOLD
      float theta_tof = math::deg2rad(0.f);
#endif

      float theta_range;
      float height_bias = 0.f;
      float length = 0.22f;
      float Gain = 200000.f;

      float r = 10000.f;     //计算k
      float r_inst = 10000.f;//判断阈值
      void r_calc(float dis, float theta_b, float height,
                  JumpTarget jump_target_);
    } r_data_;

    void handle(float s_dot, float phi_dot, TOFComm* tof_comm, float height,
                float theta_b,
                JumpTarget jump_target_);  // 处理tof数据, called in Observer()
    void reset(TOFComm* tof_comm);  // 重置tof数据, called when prepare for jump
    bool IsTofAvailable(uint8_t& reject_count, float new_dis, bool working_flag,
                        bool& need_reset);
    bool IsResetFrameValid(uint16_t raw_left, uint16_t raw_right) const;
  } tof_data_;

  struct PowerControl {
    void Init();
    void Observe(const WheelLeggedChassis& chassis);
    float MotorPowerEstimate(Motor::Type_e type, float torque,
                             float omega) const;
    float ChassisPowerEstimate(float torque_l, float omega_l, float torque_r,
                               float omega_r);
    float ExtraPower(float max, uint16_t cap_voltage,
                     uint16_t referee_power_limit, uint16_t referee_buffer);
    // 限制目标速度
    void KinematicLimit(KinematicLimits& limit);
    // 限制输出力矩
    void WheelTorqueLimitLqr(WheelLeggedChassis& chassis, Matrix_f32<4, 10>& K,
                             Matrix_f32<10, 1>& x_delta);
    void WheelTorqueLimitPid(WheelLeggedChassis& chassis);
    float C620Intensity2Torque(float intensity);  // M3508电机屁股力矩输出

    bool power_overflow = false;  // 是否功率溢出

    bool two_wheels_mode = false;  // 两轮车 施密特触发

    bool cap_voltage_low = false;  // 超电电压判断 施密特触发

    // 实际最大功率 = 裁判系统功率限制 + 缓冲能量闭环 + 超电能量闭环
    uint16_t cap_voltage;          // 超电电压 0~26000mV
    uint16_t referee_power_limit;  // 裁判系统功率限制
    uint16_t referee_buffer;       // 缓冲能量
    uint16_t extra_power_limit;    // 能量闭环提供的最大额外功率

    float total_power_limit;      // 实际最大功率
    uint16_t custom_power_limit;  // 用户自定义功率限制

    float torque_l, torque_r;  // 3508电机屁股 N·m
    float omega_l, omega_r;    // 3508电机屁股 rad/s

    float restricted_torque_l;  // 限制后的左轮力矩(过减速箱)
    float restricted_torque_r;  // 限制后的右轮力矩(过减速箱)
    float restricted_power;     // 限制后的功率
    float restricted_rate;

    // const float extra_power_limit_minimum = 0.f;
    // const float extra_power_limit_economy = 100.f;
    // const float extra_power_limit_normal = 150.f;

    struct Estimation {
      float wheel_l;
      float wheel_r;
      float chassis;
      LowPassFilter chassis_power_filter{0.05};
    } power_estimation;

    // 电机功率模型
    struct Model {
      struct M3508 {
        const float k_T_omega = 0.99934f;
        const float k_T2 = 445.1901f;
        const float k_abs_omega = 0.022441f;
      } m3508;
    } power_model;
    const uint16_t static_power = 10;  // 底盘静息功率

    // 功率到目标速度系数 v_ref = k * sqrt(P) omega_ref = k * sqrt(P)
    struct Power2VelocityLimit {
      const float k_v = 0.20f;
      const float k_omega = 1.8f;
    } power2limit;

    const uint8_t buffer_energy_target =
        40;  // 超电控制缓冲能量目标值 超电工作时不应低于此值
    const uint8_t buffer_energy_min = 15;  // 最低缓冲能量 低于此值放弃平衡
    const uint8_t cap_voltage_min = 18;    // 最低电容电压

    LowPassFilter velocity_max_filter{0.05, 2.7},
        yaw_velocity_max_filter{0.05, 5 * PI};
  } power_control_;

  // 限制轮子转速
  PID speed_limit_controller_ = PID(0.4, 0, 0.1, 0, 4, 0.1);

 private:
  AverageDerivative l_l_ddot_calculator_ = AverageDerivative(100);
  AverageDerivative l_r_ddot_calculator_ = AverageDerivative(100);

  // now power mode determine max extra power(capacity) we use
  // enum class PowerMode { NORMAL, ECONOMY, MINIMUM } power_mode_;

  PID leg_angle_difference_limit_ = PID(150.f, 0.f, 10.f, 0.f, 50.f, 0.1f);

  PID adjust_leg_angle_l_ = PID(25.f, 0.f, 10.f, 0.f, 50.f, 0.1f);
  PID adjust_leg_angle_r_ = PID(25.f, 0.f, 10.f, 0.f, 50.f, 0.1f);
  const float adjustlegangledamp = 1.2f;

  // Check if the main loop is running at 1000Hz
  uint16_t loop_count_ = 0;
  uint32_t loop_count_start_tick_;
  uint16_t last_500ms_count_ = 0;

  uint32_t chassis_start_tick_ = 0;

  const float kThetaLSafetyThreshold = math::deg2rad(60.f);

  // multi-pose recovery
  struct MechanicalRecoverPara {
    // distance between robot mass center and rotate axis
    const float gravity_arm_roll_ = 0.2146;  // m
    // included angle of hip axis and the line of gimbal and armor on ground
    const float axis_included_angle_ = math::deg2rad(40.61);
    // distance between robot mass center and bumper
    const float gravity_arm_pitch_ = 0.26971;  // m
    // angle of bottom plane and gravity arm
    const float bottom_arm_angle_ = math::deg2rad(21 + 10);
  } mech_recover_para_;
  struct TurnOverCriticality {
    const float pitch_angle = 62;
    const float roll_angle = 42;
  } turn_over_criticality_;  // absolute angle(deg)
  struct RecoverCriticality {
    const float roll_angle = 30;
  } recover_criticality_;  // absolute angle(deg)
  struct RotateLegCriticality {
    const float pitch_back = -120;
    const float pitch_front = 160;
    const float pitch_back_left_on_ground = -120;
    const float pitch_back_right_on_ground = -90;
    const float pitch_front_left_on_ground = 120;
    const float pitch_front_right_on_ground = 130;
  } rotate_leg_criticality_;  // absolute leg angle(deg)

  struct BodyEulerAngle {  // (deg)
    float roll;
    float pitch;
    float yaw;
  } absolute_pose_;  // define it for convenience, pitch range of absolute pose
                     // is (-180,180) rather than (-90,90)
  uint32_t rotate_tick_ =
      0;  // change to TURNBODY state if rotate_tick_ reaches
          // rotate_tick_limit_, to avoid landscape problem
  uint32_t turnover_tick_ =
      0;  // increase turnover torque if turnover_tick_ reaches
          // larger_torque_tick_, and maximum output if it reaches
          // largest_torque_tick_ in RaceMode
  uint32_t pitch_recovered_tick_ = 0;
  bool larger_torque_flag_ = false;
  bool largest_torque_flag_ = false;
  const uint32_t rotate_tick_limit_ = 3000;
  const uint32_t larger_torque_tick_ = 5000;
  const uint32_t largest_torque_tick_ = 9000;

  float friction_control_k_;
};

#endif  // WHEEL_LEGGED_CHASSIS_H
