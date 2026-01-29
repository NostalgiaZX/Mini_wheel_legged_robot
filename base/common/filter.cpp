/**
 ******************************************************************************
 * @file    filter.cpp/h
 * @brief   Filters. 滤波算法实现
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "filter.h"

float LowPassFilter::update(const float input) {
  input_ = input;
  output_ = output_ * (1 - k_) + input_ * k_;
  return output_;
}

void AverageDerivative::reset() {
  while (!data_.empty()) {
    data_.pop();
  }
}

float AverageDerivative::update(float input) {
  data_.push(input);
  while (data_.size() > period_ + 1) {
    data_.pop();
  }
  if (data_.size() <= period_ / 2) {
    return 0.f;
  }
  return (input - data_.front()) / (float)(data_.size() - 1) * 1e3f;
}

void IIR_Filter::reset(float val) {
  for (uint8_t i = 0; i < order_; ++i) {
    pre_x_[i] = val;
    pre_y_[i] = val;
  }
}

float IIR_Filter::update(float input) {
  pre_x_[0] = input;
  float output = pre_x_[0] * b_[0];
  for (uint8_t j = 1; j < order_; ++j) {
    output += b_[j] * pre_x_[j] - a_[j] * pre_y_[j];
  }
  for (uint8_t k = order_ - 1; k > 0; --k) {
    pre_x_[k] = pre_x_[k - 1];
    pre_y_[k] = pre_y_[k - 1];
  }
  output_ = output;
  pre_y_[0] = output_;
  return output;
}
