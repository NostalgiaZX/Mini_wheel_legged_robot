#include "servo.h"
// 真机标定: direction=-1翻转该舵机反馈/目标方向, 使控制坐标系与设计正方向一致
servo servo_fl(1, 1);
servo servo_bl(2, -1);
servo servo_fr(4, -1);
servo servo_br(3, 1);

servo* servos[4]={
    &servo_fl,
    &servo_bl,
    &servo_fr,
    &servo_br
};

// 标定方法: 腿摆到设计零位姿态, offset临时置0, 读status_.angle取负再乘direction_
// 顺序与servos[]一致: fl/bl/fr/br (对应ID 1/2/4/3)
const float kServoAngleOffsetDeg[4] = {
    274.236f,        // servo_fl(ID1)
    -240.6539993f,   // servo_bl(ID2)
    -98.06101f,      // servo_fr(ID4)
    174.2729988f,    // servo_br(ID3)
};

void InitServoOffsets() {
    for (uint8_t i = 0; i < 4; i++) {
        servos[i]->angle_offset_deg_ = kServoAngleOffsetDeg[i];
    }
}
