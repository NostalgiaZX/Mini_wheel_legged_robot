
#ifndef MINI_WHEEL_LEGGED_ROBOT_SERVO_H
#define MINI_WHEEL_LEGGED_ROBOT_SERVO_H
#include <cstdint>

enum work_status {
    IDLE,
    WRITING,
    READING
};

struct servo_status {
    work_status state;
    uint16_t angle;
    uint16_t speed;
    uint16_t load;
    uint8_t voltage;
    uint8_t temp;
    uint8_t error;
    uint8_t current;
}typedef ss;

// ST3215位置单位换算: 0.087度/单位, 机械中位2048对应原始角度0deg
constexpr float kServoDegPerUnit = 0.087f;
constexpr int32_t kServoCenterRaw = 2048;

class servo {
public:
    servo(uint8_t id) {
        id_=id;
    };
    uint8_t id_;
    ss status_;
    float intensity_;
    // 目标角度(deg), 机械中位(2048)对应0deg, 由控制环写入, applyintensity()读取并打包发送
    float target_angle_deg_ = 0.f;
    // 机械零位标定偏移(deg), 用法与原hip/knee电机的JointMotorOffset一致:
    // 加到舵机自身原始角度上, 使target_angle_deg_=0对应腿部设计零位(而非舵机自身中位)。
    // 安装后需实测: 把腿摆到设计零位姿态, 读RealAngleDeg()(此时offset设为0)得到的原始角度
    // 取负即为该项offset
    float angle_offset_deg_ = 0.f;

    // 反馈的真实角度(deg) = 原始角度(以2048为0点) + angle_offset_deg_
    float RealAngleDeg() const {
        return (float)((int32_t)status_.angle - kServoCenterRaw) * kServoDegPerUnit +
               angle_offset_deg_;
    }
};
extern servo* servos[4];

// 四个舵机的机械零位标定偏移(deg), 顺序与servos[]一致: fl/bl/fr/br
// TODO: 占位值, 需按标定方法(腿摆到设计零位姿态, 读RealAngleDeg()取负)实测后填入
extern const float kServoAngleOffsetDeg[4];

// 把kServoAngleOffsetDeg写入对应servo的angle_offset_deg_, 上电后调用一次
void InitServoOffsets();

#endif //MINI_WHEEL_LEGGED_ROBOT_SERVO_H