/**
 ******************************************************************************
 * @file    timer.h
 * @brief   Timer based on HAL_GetTick().
 ******************************************************************************
 * Copyright (c) 2025 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef TIMER_H
#define TIMER_H

#include "main.h"

class Timer {
 public:
  Timer() : duration_(0), start_time_(0) {};
  Timer(const uint32_t duration) : duration_(duration), start_time_(0) {}

  void SetDuration(const uint32_t duration) { duration_ = duration; }
  void Reset() { start_time_ = HAL_GetTick(); }
  uint32_t TimePassed() const { return HAL_GetTick() - start_time_; }
  uint32_t GetDuration() const { return duration_; }
  bool Triggered() const { return HAL_GetTick() - start_time_ >= duration_; }

 private:
  uint32_t duration_;
  uint32_t start_time_;
};

class Counter {
 public:
  Counter() : count_(0), duration_(0) {};
  Counter(const uint32_t duration) : count_(0), duration_(duration) {}

  void SetDuration(const uint32_t duration) { duration_ = duration; }
  void Reset() { count_ = 0; }
  void Increment() { count_++; }
  uint32_t GetCount() const { return count_; }
  uint32_t GetDuration() const { return duration_; }
  bool Triggered() const { return count_ >= duration_; }
  bool ResetTriggered() {
    if (count_ >= duration_) {
      count_ = 0;
      return true;
    }
    return false;
  }

 private:
  uint32_t count_;
  uint32_t duration_;
};

#endif  // TIMER_H
