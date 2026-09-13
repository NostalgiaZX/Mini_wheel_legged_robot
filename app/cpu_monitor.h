/**
 ******************************************************************************
 * @file    cpu_monitor.cpp/h
 * @brief   Per-task CPU utilization monitor. 各 RTOS 线程 CPU 占有率统计
 * @note    基于 FreeRTOS run-time stats + DWT->CYCCNT。需在 FreeRTOSConfig.h
 *          打开 configGENERATE_RUN_TIME_STATS / configUSE_TRACE_FACILITY，
 *          并把 portCONFIGURE_TIMER_FOR_RUN_TIME_STATS / portGET_RUN_TIME_
 *          COUNTER_VALUE 指到本文件的 cpuStatsTimerInit / cpuStatsGetCycles。
 ******************************************************************************
 * Copyright (c) 2026 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef CPU_MONITOR_H
#define CPU_MONITOR_H

#include <cstdint>

#ifdef __cplusplus
extern "C" {
#endif
void cpuStatsTimerInit(void);
unsigned long cpuStatsGetCycles(void);
#ifdef __cplusplus
}
#endif

class CpuMonitor {
 public:
  static constexpr uint32_t maxtasks = 16;

  struct TaskLoad {
    const char* name;
    uint16_t cpu_permille;
    uint16_t stack_free_words;
  };

  struct NamedLoad {
    uint16_t control;
    uint16_t motor;
    uint16_t can;
    uint16_t imu;
    uint16_t minipc;
    uint16_t referee;
    uint16_t debug;
    uint16_t idle;
    uint16_t control_stack;
    uint16_t motor_stack;
    uint16_t can_stack;
    uint16_t imu_stack;
    uint16_t minipc_stack;
    uint16_t referee_stack;
    uint16_t debug_stack;
    uint16_t idle_stack;
  };

  void Init();
  void Update();

  uint16_t total_load_permille() const { return total_load_permille_; }
  const TaskLoad* tasks() const { return tasks_; }
  uint32_t task_count() const { return task_count_; }
  const NamedLoad& named_load() const { return named_load_; }

 private:
  static constexpr uint32_t sampletime = 500;

  struct Prev {
    void* handle;
    uint32_t counter;
  };

  Prev prev_[maxtasks];
  uint32_t prev_count_ = 0;
  uint32_t prev_total_ = 0;
  uint32_t last_update_tick_ = 0;

  TaskLoad tasks_[maxtasks];
  uint32_t task_count_ = 0;
  uint16_t total_load_permille_ = 0;
  NamedLoad named_load_ = {};
};

extern CpuMonitor cpu_monitor;

#endif  // CPU_MONITOR_H
