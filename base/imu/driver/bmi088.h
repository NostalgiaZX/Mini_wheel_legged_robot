/**
 ******************************************************************************
 * @file    bmi088.cpp/h
 * @brief   BMI088(6-axis-IMU) driver. BMI088(6轴IMU)驱动
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef BMI088_H
#define BMI088_H

#include <stdint.h>
#include "hardware_config.h"

#define BMI088_USE_SPI
// #define BMI088_USE_IIC

#define BMI088_TEMP_FACTOR 0.125f
#define BMI088_TEMP_OFFSET 23.0f

#define BMI088_WRITE_ACCEL_REG_NUM 6
#define BMI088_WRITE_GYRO_REG_NUM 6

#define BMI088_GYRO_DATA_READY_BIT 0
#define BMI088_ACCEL_DATA_READY_BIT 1
#define BMI088_ACCEL_TEMP_DATA_READY_BIT 2

#define BMI088_LONG_DELAY_TIME 80
#define BMI088_COM_WAIT_SENSOR_TIME 150

#define BMI088_ACCEL_IIC_ADDRESSE (0x18 << 1)
#define BMI088_GYRO_IIC_ADDRESSE (0x68 << 1)

#define BMI088_ACCEL_RANGE_3G
// #define BMI088_ACCEL_RANGE_6G
// #define BMI088_ACCEL_RANGE_12G
// #define BMI088_ACCEL_RANGE_24G

#define BMI088_GYRO_RANGE_2000
// #define BMI088_GYRO_RANGE_1000
// #define BMI088_GYRO_RANGE_500
// #define BMI088_GYRO_RANGE_250
// #define BMI088_GYRO_RANGE_125

#define BMI088_ACCEL_3G_SEN 0.0008974358974f
#define BMI088_ACCEL_6G_SEN 0.00179443359375f
#define BMI088_ACCEL_12G_SEN 0.0035888671875f
#define BMI088_ACCEL_24G_SEN 0.007177734375f

#define BMI088_GYRO_2000_SEN 0.00106526443603169529841533860381f
#define BMI088_GYRO_1000_SEN 0.00053263221801584764920766930190693f
#define BMI088_GYRO_500_SEN 0.00026631610900792382460383465095346f
#define BMI088_GYRO_250_SEN 0.00013315805450396191230191732547673f
#define BMI088_GYRO_125_SEN 0.000066579027251980956150958662738366f

#define BMI088_ACCEL_DMA_LEN 8
#define BMI088_GYRO_DMA_LEN 9
#define BMI088_TEMP_DMA_LEN 4

enum {
  BMI088_DMA_IDLE = 0,
  BMI088_DMA_ACCEL,
  BMI088_DMA_GYRO,
  BMI088_DMA_TEMP,
};

// BMI088 三段式(accel→gyro→temp) DMA 会话状态与收发缓冲
typedef struct {
  volatile uint8_t state;  // BMI088_DMA_*; 在 DMA 完成中断中修改, 故 volatile
  uint8_t accel_tx[BMI088_ACCEL_DMA_LEN];
  uint8_t accel_rx[BMI088_ACCEL_DMA_LEN];
  uint8_t gyro_tx[BMI088_GYRO_DMA_LEN];
  uint8_t gyro_rx[BMI088_GYRO_DMA_LEN];
  uint8_t temp_tx[BMI088_TEMP_DMA_LEN];
  uint8_t temp_rx[BMI088_TEMP_DMA_LEN];
} bmi088_dma_t;

extern bmi088_dma_t bmi088_dma;

enum {
  BMI088_NO_ERROR = 0x00,
  BMI088_ACC_PWR_CTRL_ERROR = 0x01,
  BMI088_ACC_PWR_CONF_ERROR = 0x02,
  BMI088_ACC_CONF_ERROR = 0x03,
  BMI088_ACC_SELF_TEST_ERROR = 0x04,
  BMI088_ACC_RANGE_ERROR = 0x05,
  BMI088_INT1_IO_CTRL_ERROR = 0x06,
  BMI088_INT_MAP_DATA_ERROR = 0x07,
  BMI088_GYRO_RANGE_ERROR = 0x08,
  BMI088_GYRO_BANDWIDTH_ERROR = 0x09,
  BMI088_GYRO_LPM1_ERROR = 0x0A,
  BMI088_GYRO_CTRL_ERROR = 0x0B,
  BMI088_GYRO_INT3_INT4_IO_CONF_ERROR = 0x0C,
  BMI088_GYRO_INT3_INT4_IO_MAP_ERROR = 0x0D,

  BMI088_SELF_TEST_ACCEL_ERROR = 0x80,
  BMI088_SELF_TEST_GYRO_ERROR = 0x40,
  BMI088_NO_SENSOR = 0xFF,
};

extern float BMI088_ACCEL_SEN;
extern float BMI088_GYRO_SEN;

void BMI088_delay_init(void);
void BMI088_GPIO_init(void);
void BMI088_com_init(void);
void BMI088_delay_us(uint16_t us);
void BMI088_delay_ms(uint16_t ms);

void BMI088_ACCEL_NS_L(void);
void BMI088_ACCEL_NS_H(void);
void BMI088_GYRO_NS_L(void);
void BMI088_GYRO_NS_H(void);

uint8_t BMI088_read_write_byte(uint8_t txdata);

void BMI088_write_single_reg(uint8_t reg, uint8_t data);
void BMI088_read_single_reg(uint8_t reg, uint8_t* return_data);
void BMI088_read_muli_reg(uint8_t reg, uint8_t* buf, uint8_t len);

uint8_t bmi088_accel_self_test(void);
uint8_t bmi088_gyro_self_test(void);
uint8_t bmi088_accel_init(void);
uint8_t bmi088_gyro_init(void);

uint8_t BMI088_init(void);
void BMI088_read(float gyro[3], float accel[3], float* temperate);

void BMI088_temperature_read_over(uint8_t* rx_buf, float* temperate);
void BMI088_accel_read_over(uint8_t* rx_buf, float accel[3], float* time);
void BMI088_gyro_read_over(uint8_t* rx_buf, float gyro[3]);

void BMI088_read_gyro_who_am_i(void);
void BMI088_read_accel_who_am_i(void);

void BMI088_dma_tx_init(void);
void BMI088_read_dma(float gyro[3], float accel[3], float* temperate);
void BMI088_dma_rxtx_cplt(void);
void BMI088_dma_error(void);

#endif  // BMI088_H