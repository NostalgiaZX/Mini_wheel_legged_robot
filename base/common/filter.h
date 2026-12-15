/**
 ******************************************************************************
 * @file    filter.cpp/h
 * @brief   Filters. 滤波算法实现
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef FILTER_H
#define FILTER_H

class LowPassFilter {
 public:
  LowPassFilter() : LowPassFilter(1, 0) {}
  LowPassFilter(const float k) : LowPassFilter(k, 0) {}
  LowPassFilter(const float k, const float init)
      : k_(k), input_(0), output_(init) {}

  float output() const { return output_; }
  float update(float input);
  void setK(const float k) { k_ = k; }
  void reset(const float val = 0) {
    input_ = val;
    output_ = val;
  }

 private:
  float k_;
  float input_, output_;
};

#endif  // FILTER_H
