
#ifndef MINI_WHEEL_LEGGED_ROBOT_SERVO_H
#define MINI_WHEEL_LEGGED_ROBOT_SERVO_H
#include <cstdint>
#include <cmath>

enum work_status {
    IDLE,
    WRITING,
    READING
};

struct servo_status {
    work_status state;
    float angle;       // 真实角度(deg), 已加angle_offset_deg_, 机械中位为0
    float speed;       // 真实转速(RPM), BIT15方向已转成符号
    uint16_t load;     // BIT10为方向位, 低10位为幅值, 0.1%/unit
    uint8_t voltage;   // 0.1V/unit
    uint8_t temp;      // degC
    uint8_t error;     // 应答状态码
}typedef ss;

// ST3215位置单位换算: 0.087度/单位, 机械中位2048对应原始角度0deg
constexpr float kServoDegPerUnit = 0.087f;
// Historical ramp: speed_raw = 500 corresponds to ~43.5 deg/s.
constexpr float kServoSpeedRpmPerUnit = kServoDegPerUnit / 6.f;
constexpr int32_t kServoCenterRaw = 2048;

class servo {
public:
    servo(uint8_t id, int8_t direction = 1) : id_(id), direction_(direction) {};
    float Decode(int32_t raw) const {
        return direction_ * ((raw - kServoCenterRaw) * kServoDegPerUnit + angle_offset_deg_);
    }
    int32_t Encode(float target_deg) const {
        const float degrees = direction_ * target_deg - angle_offset_deg_;
        const int32_t raw = kServoCenterRaw + (int32_t)std::lround(degrees / kServoDegPerUnit);
        return raw < 0 ? 0 : (raw > 4094 ? 4094 : raw);
    }
    uint8_t id_;
    // 安装转向: 1=与设计正方向一致, -1=反向(镜像安装). 目标角编码和反馈角解析
    // 都乘它, 保证target_angle_deg_/status_.angle始终在设计坐标系下
    int8_t direction_;
    ss status_{};
    volatile uint32_t feedback_ms_ = 0;
    float intensity_;
    // 目标角度(deg), 机械中位(2048)对应0deg, 由控制环写入, applyintensity()读取并打包发送
    float target_angle_deg_ = 150.f;
    // 机械零位标定偏移(deg), 用法与原hip/knee电机的JointMotorOffset一致:
    // 加在舵机自身原始角度上(乘direction_之前), 使target_angle_deg_=0对应腿部设计零位
    // (而非舵机自身中位)。安装后需实测: 把腿摆到设计零位姿态, offset临时置0,
    // 读status_.angle取负后再乘direction_即为该项offset
    float angle_offset_deg_ = 0.f;
};
extern servo* servos[4];

// 四个舵机的机械零位标定偏移(deg), 顺序与servos[]一致: fl/bl/fr/br
// 标定方法: 腿摆到设计零位姿态, offset临时置0, 读status_.angle取负再乘direction_
extern const float kServoAngleOffsetDeg[4];

// 把kServoAngleOffsetDeg写入对应servo的angle_offset_deg_, 上电后调用一次
void InitServoOffsets();

#endif //MINI_WHEEL_LEGGED_ROBOT_SERVO_H