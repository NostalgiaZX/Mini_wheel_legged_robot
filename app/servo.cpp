
#include "servo.h"
// 舵机2(左后)和3(右前)实际转向与设计正方向相反, 用direction=-1翻转
servo servo_fl(1, 1);
servo servo_bl(2, -1);
servo servo_fr(3, 1);
servo servo_br(4, -1);

servo* servos[4]={
    &servo_fl,
    &servo_bl,
    &servo_fr,
    &servo_br
};

// 标定方法: 腿摆到设计零位姿态, offset临时置0, 读status_.angle取负再乘direction_
const float kServoAngleOffsetDeg[4] = {
    274.236f,  // servo_fl
    -240.6539993f,  // servo_bl
    174.2729988f,  // servo_fr
    -98.06101f,  // servo_br
};

void InitServoOffsets() {
    for (uint8_t i = 0; i < 4; i++) {
        servos[i]->angle_offset_deg_ = kServoAngleOffsetDeg[i];
    }
}