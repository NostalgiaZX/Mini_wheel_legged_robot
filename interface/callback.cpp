/**
 ******************************************************************************
 * @file    callback.cpp/h
 * @brief   Interrupt request callback. 中断回调管理
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "interface/callback.h"

#include "can.h"
#include "gpio.h"
#include "spi.h"
#include "tim.h"

#include "usart.h"
#include "app/st3215.h"
#include "app/imu_monitor.h"
#include "hardware_config.h"

#include "app/motor_monitor.h"
#include "base/imu/driver/bmi088.h"
#include "base/remote/remote.h"

extern RC rc;

// CAN receive callback
// CAN接收回调
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan) {
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];
  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);

  motorsCanRxMsgHandle(hcan, rx_header, rx_data);
}

// UART transmit callback
// UART发送中断回调
void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance == USART6) {
    st3215_on_tx_complete();
  }
}

// UART receive callback
// UART接收中断回调
void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
  if (rc.uartCheck(huart)) {
    rc.rxCallback();
  }
  if (huart->Instance == USART6) {
    st3215_on_byte_received(ptrread);
    HAL_UART_Receive_IT(&huart6, &ptrread, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance == USART6) {
    // RXNE=0 时 HAL 的错误分支不会读 DR，需用读 SR+DR 序列清 ORE 等标志，否则 EIE 会反复重入
    if ((huart->Instance->SR & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0U) {
      __HAL_UART_CLEAR_OREFLAG(huart);
    }
    HAL_UART_Receive_IT(&huart6, &ptrread, 1);
  }
}

// UART idle callback. Called in stm32f4xx_it.c USARTx_IRQHandler()
// UART空闲中断处理，在stm32f4xx_it.c的USARTx_IRQHandler()函数中调用
void User_UART_IdleHandler(UART_HandleTypeDef* huart) {
  // Judge if idle enabled. 判断空闲中断是否使能
  if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) != RESET) {
    // Clear idle flag. 清除空闲中断标记
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    // idle中断回调
    if (rc.uartCheck(huart)) {
      rc.idleCallback();
    }
  }
}

// USB CDC. Called in usbd_cdc_if CDC_Receive_FS()
// USB接收回调函数，在usbd_cdc_if的CDC_Receive_FS()函数中调用
void User_USB_CDC_RxMsgCallback(uint8_t* Buf, uint32_t* Len) {}

// EXTI callback
// 外部中断回调
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {}

// SPI receive complete callback
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef* hspi) {
  if (board_imu.spicheck(hspi)) {
    BMI088_dma_rxtx_cplt();
  }
}

// SPI error callback (BMI088 DMA)
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef* hspi) {
  if (board_imu.spicheck(hspi)) {
    BMI088_dma_error();
  }
}
