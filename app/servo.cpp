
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