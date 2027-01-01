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

#include <cstdint>
#include <queue>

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

class AverageDerivative {
 public:
  AverageDerivative(uint16_t period) : period_(period) {}
  void reset();
  float update(float input);

 private:
  uint16_t period_;
  std::queue<float> data_;
};

// use with MATLAB "Filter Designer" module in "Signal Processing Toolbox"
// Ref blog: https://www.cnblogs.com/zyy-summary/p/13329713.html
class IIR_Filter {
 public:
  // make sure the length of a_, b_ is equal to order_
  IIR_Filter(const uint8_t& order, const float* a, const float* b,
             float init = 0)
      : order_(order) {
    a_ = new float[order];
    b_ = new float[order];
    pre_x_ = new float[order];
    pre_y_ = new float[order];
    for (uint8_t i = 0; i < order; ++i) {
      a_[i] = a[i];
      b_[i] = b[i];
      pre_x_[i] = init;
      pre_y_[i] = init;
    }
  };
  IIR_Filter() {
    order_ = 1;
    a_ = nullptr;
    b_ = new float[1];
    pre_x_ = new float[1];
    pre_y_ = nullptr;
    b_[0] = 1;
    pre_x_[0] = 0;
  }
  void reset(float val = 0);
  float update(float input);
  float output() const { return output_; }
  ~IIR_Filter() {
    delete[] a_;
    delete[] b_;
    delete[] pre_x_;
    delete[] pre_y_;
  }

 private:
  uint8_t order_;
  float *a_, *b_;
  float *pre_x_, *pre_y_;
  float output_;
};

#endif  // FILTER_H