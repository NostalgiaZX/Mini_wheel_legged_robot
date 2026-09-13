/**
 ******************************************************************************
 * @file    cpu_monitor.cpp/h
 * @brief   Per-task CPU utilization monitor. 各 RTOS 线程 CPU 占有率统计
 ******************************************************************************
 * Copyright (c) 2026 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/cpu_monitor.h"
#include <cstring>
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

CpuMonitor cpu_monitor;

struct NamedSlot {
  const char* name;
  uint16_t CpuMonitor::NamedLoad::* cpu_field;
  uint16_t CpuMonitor::NamedLoad::* stack_field;
};
constexpr NamedSlot NamedSlots[] = {
    {"control_task", &CpuMonitor::NamedLoad::control,
     &CpuMonitor::NamedLoad::control_stack},
    {"motor_task", &CpuMonitor::NamedLoad::motor,
     &CpuMonitor::NamedLoad::motor_stack},
    {"can_task", &CpuMonitor::NamedLoad::can, &CpuMonitor::NamedLoad::can_stack},
    {"imu_task", &CpuMonitor::NamedLoad::imu, &CpuMonitor::NamedLoad::imu_stack},
    {"minipc_comm_task", &CpuMonitor::NamedLoad::minipc,
     &CpuMonitor::NamedLoad::minipc_stack},
    {"referee_comm_task", &CpuMonitor::NamedLoad::referee,
     &CpuMonitor::NamedLoad::referee_stack},
    {"debugTask", &CpuMonitor::NamedLoad::debug,
     &CpuMonitor::NamedLoad::debug_stack},
    {"IDLE", &CpuMonitor::NamedLoad::idle, &CpuMonitor::NamedLoad::idle_stack},
};

extern "C" void cpuStatsTimerInit(void) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

extern "C" unsigned long cpuStatsGetCycles(void) {
  return (unsigned long)DWT->CYCCNT;
}

void CpuMonitor::Init() {
  prev_count_ = 0;
  prev_total_ = cpuStatsGetCycles();
  task_count_ = 0;
  total_load_permille_ = 0;
  last_update_tick_ = xTaskGetTickCount();
}

void CpuMonitor::Update() {
  const uint32_t now_tick = xTaskGetTickCount();
  if ((uint32_t)(now_tick - last_update_tick_) < sampletime) {
    return;
  }
  last_update_tick_ = now_tick;

  static TaskStatus_t status[maxtasks];
  uint32_t total_now = 0;
  UBaseType_t n = uxTaskGetSystemState(status, maxtasks, &total_now);
  if (n == 0) {
    return;
  }
  if (n > maxtasks) {
    n = maxtasks;
  }

  if (prev_count_ == 0) {
    for (UBaseType_t i = 0; i < n; i++) {
      prev_[i].handle = (void*)status[i].xHandle;
      prev_[i].counter = status[i].ulRunTimeCounter;
    }
    prev_count_ = n;
    prev_total_ = total_now;
    return;
  }

  const uint32_t total_delta = total_now - prev_total_;
  prev_total_ = total_now;

  const void* idle_handle = (const void*)xTaskGetIdleTaskHandle();
  uint32_t idle_delta = 0;

  named_load_ = NamedLoad{};
  task_count_ = n;
  for (UBaseType_t i = 0; i < n; i++) {
    uint32_t prev_counter = 0;
    for (uint32_t j = 0; j < prev_count_; j++) {
      if (prev_[j].handle == (void*)status[i].xHandle) {
        prev_counter = prev_[j].counter;
        break;
      }
    }
    const uint32_t d = status[i].ulRunTimeCounter - prev_counter;
    const uint16_t permille =
        total_delta ? (uint16_t)((uint64_t)d * 1000u / total_delta) : 0;

    tasks_[i].name = status[i].pcTaskName;
    tasks_[i].cpu_permille = permille;
    tasks_[i].stack_free_words = status[i].usStackHighWaterMark;

    for (const auto& slot : NamedSlots) {
      if (std::strncmp(tasks_[i].name, slot.name,
                       configMAX_TASK_NAME_LEN - 1) == 0) {
        named_load_.*(slot.cpu_field) = permille;
        named_load_.*(slot.stack_field) = tasks_[i].stack_free_words;
        break;
      }
    }

    if ((void*)status[i].xHandle == idle_handle) {
      idle_delta = d;
    }
  }

  total_load_permille_ =
      total_delta? (uint16_t)(1000u - (uint64_t)idle_delta * 1000u / total_delta) : 0;

  for (UBaseType_t i = 0; i < n; i++) {
    prev_[i].handle = (void*)status[i].xHandle;
    prev_[i].counter = status[i].ulRunTimeCounter;
  }
  prev_count_ = n;
}
