/**
******************************************************************************
 * @file    trigger.cpp/h
 * @brief   trigger. 触发器实现
 ******************************************************************************
 * Copyright (c) 2026 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#ifndef TRIGGER_H
#define TRIGGER_H

template <class T>
class SchmittTrigger {
  public:
    SchmittTrigger(void): SchmittTrigger(0.f, 0.f) {}
    SchmittTrigger(T upper_threshold, T lower_threshold, bool init_state = false)
      : upper_threshold_(upper_threshold), lower_threshold_(lower_threshold), state_(init_state) {}

    void SetUpperThreshold(const T upper_threshold) { upper_threshold_ = upper_threshold; }
    void SetLowerThreshold(const T lower_threshold) { lower_threshold_ = lower_threshold; }
    void SetThresholds(const T upper_threshold, const T lower_threshold) {
        upper_threshold_ = upper_threshold;
        lower_threshold_ = lower_threshold;
    }
    void SetState(const bool state) { state_ = state; }
    void StateInverse(void) { state_ = !state_; }

    T GetUpperThreshold(void) const { return upper_threshold_; }
    T GetLowerThreshold(void) const { return lower_threshold_; }
    bool GetState(void) const { return state_; }

    bool isTriggered(const T value) {
      if (value > upper_threshold_) {
        state_ = true;
      } else if (value < lower_threshold_) {
        state_ = false;
      }
      return state_;
    }

  private:
    T upper_threshold_;
    T lower_threshold_;
    bool state_;
};


template <class T>
class InverseSchmittTrigger {
  public:
    InverseSchmittTrigger(void): InverseSchmittTrigger(0.f, 0.f) {}
    InverseSchmittTrigger(T upper_threshold, T lower_threshold, bool init_state = false)
      : upper_threshold_(upper_threshold), lower_threshold_(lower_threshold), state_(init_state) {}

    void SetUpperThreshold(const T upper_threshold) { upper_threshold_ = upper_threshold; }
    void SetLowerThreshold(const T lower_threshold) { lower_threshold_ = lower_threshold; }
    void SetThresholds(const T upper_threshold, const T lower_threshold) {
        upper_threshold_ = upper_threshold;
        lower_threshold_ = lower_threshold;
    }
    void SetState(const bool state) { state_ = state; }
    void StateInverse(void) { state_ = !state_; }

    T GetUpperThreshold(void) const { return upper_threshold_; }
    T GetLowerThreshold(void) const { return lower_threshold_; }
    bool GetState(void) const { return state_; }

    bool isTriggered(const T value) {
        if (value > upper_threshold_) {
          state_ = false;
        } else if (value < lower_threshold_) {
          state_ = true;
        }
        return state_;
      }

private:
    T upper_threshold_;
    T lower_threshold_;
    bool state_;
};

#endif //TRIGGER_H
