
#include "servo.h"
servo servo_fl(1);
servo servo_bl(2);
servo servo_fr(3);
servo servo_br(4);

servo* servos[4]={
    &servo_fl,
    &servo_bl,
    &servo_fr,
    &servo_br
};

// TODO: 占位值, 需按标定方法(腿摆到设计零位姿态, 读RealAngleDeg()取负)实测后填入
const float kServoAngleOffsetDeg[4] = {
    0.f,  // servo_fl
    0.f,  // servo_bl
    0.f,  // servo_fr
    0.f,  // servo_br
};

void InitServoOffsets() {
    for (uint8_t i = 0; i < 4; i++) {
        servos[i]->angle_offset_deg_ = kServoAngleOffsetDeg[i];
    }
}