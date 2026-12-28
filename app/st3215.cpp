#include "st3215.h"
#include <cmath>
#include <cstring>
// sync write: addr 0x2A(目标位置,2字节), mode 0 位置伺服模式
uint8_t data_write[datalen_write]={
    0xFF,0xFF,0XFE,0x10,0x83,0x2A,0x02,
    0x01,0x00,0x00,
    0x02,0x00,0x00,
    0x03,0x00,0x00,
    0x04,0x00,0x00,
    0x00
};
//sync read: addr 0x38, 8 bytes/servo(position/speed/load/voltage/temp), ids 1~4 (LEN = n+4 = 0x08)
uint8_t data_read[datalen_read]={
    0xFF,0xFF,0xFE,0x08,0x82,0x38,0x08,0x01,0x02,0x03,0x04,0x00
};

uint8_t ptrread=0;


enum class RxState : uint8_t {
    kHeader1,
    kHeader2,
    kId,
    kLength,
    kStatus,
    kParams,
    kChecksum
};

RxState rx_state = RxState::kHeader1;
uint8_t rx_frame[READ_FRAME_LEN];
uint8_t rx_index = 0;
uint8_t rx_param_len = 0;

// Check Sum = ~(ID + LENGTH + STATUS + Parameter1 + ... + ParameterN)
uint8_t frame_checksum(const uint8_t* frame, uint8_t total_len) {
    uint16_t sum = 0;
    for (uint8_t i = 2; i < total_len - 1; ++i) {
        sum += frame[i];
    }
    return (uint8_t)(~sum);
}

void reset_frame() {
    rx_state = RxState::kHeader1;
    rx_index = 0;
}

void handle_complete_frame() {
    const uint8_t total_len = rx_index;
    const uint8_t id = rx_frame[2];
    const uint8_t length_byte = rx_frame[3];
    const bool length_ok = (length_byte == READ_PARAM_LEN + 2);
    const bool checksum_ok = length_ok && (frame_checksum(rx_frame, total_len) == rx_frame[total_len - 1]);

    // 单总线TX会回读自身请求帧, 长度不符的帧直接丢弃; 不能在此结束READING,
    // 否则读请求的回显会在真正应答到达前把舵机置为IDLE.
    if (!length_ok || !checksum_ok) {
        return;
    }

    for (uint8_t i = 0; i < SERVO_NUM; ++i) {
        if (servos[i]->id_ != id) {
            continue;
        }
        servo* s = servos[i];
        const uint8_t* p = &rx_frame[5];
        // 位置/速度均为符号-幅值编码: BIT15为方向位, 低15位为幅值(不是二进制补码)
        const uint16_t pos_u = (uint16_t)(p[0] | (p[1] << 8));
        const int32_t angle_raw = (pos_u & 0x8000u) ? -(int32_t)(pos_u & 0x7FFFu) : (int32_t)pos_u;
        const uint16_t spd_u = (uint16_t)(p[2] | (p[3] << 8));
        const int32_t speed_raw = (spd_u & 0x8000u) ? -(int32_t)(spd_u & 0x7FFFu) : (int32_t)spd_u;
        const float servo_deg = (float)(angle_raw - kServoCenterRaw) * kServoDegPerUnit;
        s->status_.error   = rx_frame[4];
        s->status_.angle   = (float)s->direction_ * (servo_deg + s->angle_offset_deg_);
        s->status_.speed   = (float)s->direction_ * (float)speed_raw * kServoSpeedRpmPerUnit;
        s->status_.load    = (uint16_t)(p[4] | (p[5] << 8));
        s->status_.voltage = p[6];
        s->status_.temp    = p[7];
        s->status_.state = IDLE;
        return;
    }
}


void addchecksum()
{
    uint16_t sum = 0;
    for (uint16_t i = 2; i < datalen_write-1; i++)
    {
        sum += data_write[i];
    }
    data_write[datalen_write-1] = (uint8_t)(~sum);
}
void applyintensity() {
    for (uint8_t i = 0; i < SERVO_NUM; i++) {
        // 舵机自身角度 = direction_*目标角 - offset(offset是舵机坐标系零位偏置),
        // 再编码为原始位置; 与读取反馈时的"加offset后乘direction_"互为逆运算
        float raw_deg = (float)servos[i]->direction_ * servos[i]->target_angle_deg_ -
                        servos[i]->angle_offset_deg_;
        int32_t raw = kServoCenterRaw + (int32_t)std::lround(raw_deg / kServoDegPerUnit);
        if (raw < 0) raw = 0;
        if (raw > 4094) raw = 4094;
        uint8_t idx = 7 + 3 * i;
        data_write[idx] = servos[i]->id_;
        data_write[idx + 1] = (uint8_t)(raw & 0xFF);
        data_write[idx + 2] = (uint8_t)((raw >> 8) & 0xFF);
    }
}

namespace {
constexpr uint8_t kTxQueueDepth = 16;
constexpr uint8_t kTxFrameMaxLen = datalen_write;

struct TxFrame {
    uint8_t len;
    uint8_t data[kTxFrameMaxLen];
};

TxFrame tx_queue[kTxQueueDepth];
volatile uint8_t tx_head = 0;  // 写入位置(生产者)
volatile uint8_t tx_tail = 0;  // 发送位置(消费者)
volatile bool tx_busy = false; // 有一帧正在中断发送

// 需在关中断或ISR上下文调用: 若发送空闲且队列非空则启动队首帧
void tx_start_next_locked() {
    if (tx_busy || tx_head == tx_tail) {
        return;
    }
    TxFrame& frame = tx_queue[tx_tail];
    if (HAL_UART_Transmit_IT(&huart6, frame.data, frame.len) == HAL_OK) {
        tx_busy = true;
        tx_tail = (uint8_t)((tx_tail + 1u) % kTxQueueDepth);
    }
}
}  // namespace

uint8_t st3215_send_frame(const uint8_t* data, uint8_t len) {
    if (data == nullptr || len == 0u || len > kTxFrameMaxLen) {
        return 0;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t ok = 0;
    const uint8_t next_head = (uint8_t)((tx_head + 1u) % kTxQueueDepth);
    if (next_head != tx_tail) {
        TxFrame& frame = tx_queue[tx_head];
        frame.len = len;
        memcpy(frame.data, data, len);
        tx_head = next_head;
        ok = 1;
        tx_start_next_locked();
    }
    __set_PRIMASK(primask);
    return ok;
}

void st3215_on_tx_complete() {
    tx_busy = false;
    tx_start_next_locked();
}

// 单帧WRITE DATA(0x03)，用于初始化配置(运行模式/扭矩开关等)，拷入发送队列中断发送, 不阻塞
void WriteServoRegister(uint8_t id, uint8_t addr, uint16_t value, uint8_t len) {
    uint8_t frame[10];
    uint8_t param_len = len; // 1 or 2 bytes
    frame[0] = 0xFF;
    frame[1] = 0xFF;
    frame[2] = id;
    frame[3] = (uint8_t)(2 + 1 + param_len); // instr + addr + params
    frame[4] = 0x03; // WRITE DATA
    frame[5] = addr;
    frame[6] = (uint8_t)(value & 0xFF);
    uint8_t checksum_end = 7;
    if (param_len == 2) {
        frame[7] = (uint8_t)((value >> 8) & 0xFF);
        checksum_end = 8;
    }
    uint16_t sum = 0;
    for (uint8_t i = 2; i < checksum_end; i++) {
        sum += frame[i];
    }
    frame[checksum_end] = (uint8_t)(~sum);
    st3215_send_frame(frame, (uint8_t)(checksum_end + 1));
}

void servos_writing() {
    st3215_send_frame(data_write, datalen_write);
}
void servos_reading() {
    uint16_t sum = 0;
    for (uint16_t i = 2; i < datalen_read-1; i++)
    {
        sum += data_read[i];
    }
    data_read[datalen_read-1] = (uint8_t)(~sum);

    rx_state = RxState::kHeader1;
    rx_index = 0;
    for (uint8_t i=0;i<SERVO_NUM;i++) {
        servos[i]->status_.state=READING;
    }
    if (!st3215_send_frame(data_read, datalen_read)) {
        servos_read_timeout();
    }
}

uint8_t servos_all_idle() {
    for (uint8_t i=0;i<SERVO_NUM;i++) {
        if (servos[i]->status_.state != IDLE) {
            return 0;
        }
    }
    return 1;
}

void servos_read_timeout() {
    // 本轮超时，仍在READING的舵机视为读取失败：不更新其数据字段，仅结束本轮等待
    for (uint8_t i=0;i<SERVO_NUM;i++) {
        if (servos[i]->status_.state == READING) {
            servos[i]->status_.state = IDLE;
        }
    }
    reset_frame();
}

void st3215_on_byte_received(uint8_t byte) {
    switch (rx_state) {
        case RxState::kHeader1:
            if (byte == 0xFF) {
                rx_index = 0;
                rx_frame[rx_index++] = byte;
                rx_state = RxState::kHeader2;
            }
            break;
        case RxState::kHeader2:
            if (byte == 0xFF) {
                rx_frame[rx_index++] = byte;
                rx_state = RxState::kId;
            } else {
                rx_state = RxState::kHeader1;
            }
            break;
        case RxState::kId:
            rx_frame[rx_index++] = byte;
            rx_state = RxState::kLength;
            break;
        case RxState::kLength:
            rx_frame[rx_index++] = byte;
            if (byte < 2 || (byte - 2) > READ_PARAM_LEN) {
                reset_frame();
                break;
            }
            rx_param_len = byte - 2;
            rx_state = RxState::kStatus;
            break;
        case RxState::kStatus:
            rx_frame[rx_index++] = byte;
            rx_state = (rx_param_len == 0) ? RxState::kChecksum : RxState::kParams;
            break;
        case RxState::kParams:
            rx_frame[rx_index++] = byte;
            if (rx_index >= (uint8_t)(5 + rx_param_len)) {
                rx_state = RxState::kChecksum;
            }
            break;
        case RxState::kChecksum:
            rx_frame[rx_index++] = byte;
            handle_complete_frame();
            reset_frame();
            break;
    }
}
