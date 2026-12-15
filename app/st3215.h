
#ifndef MINI_WHEEL_LEGGED_ROBOT_ST3215_H
#define MINI_WHEEL_LEGGED_ROBOT_ST3215_H
#include "main.h"
#include  "usart.h"
#include  "servo.h"
#define datalen_write 20
#define datalen_read 12 // sync read request frame length (FF FF FE 08 82 38 08 id1..id4 CHECKSUM)

#define SERVO_NUM 4
#define READ_PARAM_LEN 8 // bytes read per servo starting at addr 0x38: position,speed,load,voltage,temp
#define READ_FRAME_LEN (READ_PARAM_LEN + 6) // FF FF ID LEN STATUS <params> CHECKSUM
#define SERVO_READ_TIMEOUT_MS 5 // 一轮读取的最长等待时间(1M下4舵机应答约1.4ms)，超时则放弃仍在READING的舵机

extern uint8_t data_write[datalen_write];
extern uint8_t data_read[datalen_read];

extern uint8_t ptrread;

#ifdef __cplusplus
extern "C"{
#endif
void addchecksum();
void applyintensity();
void servos_writing();
void servos_reading();
uint8_t servos_all_idle();
void servos_read_timeout();
void st3215_on_byte_received(uint8_t byte);
// 中断式发送一帧: 拷入发送队列后立即返回(不阻塞), 队列满返回0
uint8_t st3215_send_frame(const uint8_t* data, uint8_t len);
// USART6发送完成中断中调用, 续发队列中的下一帧
void st3215_on_tx_complete();
// 单帧WRITE DATA(0x03), 初始化配置用(运行模式/扭矩开关等), len=1或2字节
void WriteServoRegister(uint8_t id, uint8_t addr, uint16_t value, uint8_t len);
#ifdef __cplusplus
}
#endif
#endif