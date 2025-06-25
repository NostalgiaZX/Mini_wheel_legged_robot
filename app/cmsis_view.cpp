/**
 ******************************************************************************
 * @file    cmsis_view.cpp
 * @brief   CMSIS-View: Event Recorder, Fault Record and Fault Storage.
 * @author  Yuchen Shi
 ******************************************************************************
 * Copyright (c) 2025 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "cmsis_view.h"
#include "lib/CmsisView/event_recorder.h"

#if __ARMCC_VERSION >= 6000000 && USE_CMSIS_VIEW
// Keil 编译
CmsisView::CmsisView() {}

void CmsisView::Init() {
  EventRecorderStart();
}

void CmsisView::Handle() {
  EventStart(Channel::A, Slot::S1);
  EventStop(Channel::A, Slot::S1);
}

void CmsisView::Stop() {
  EventRecorderStop();
}

void CmsisView::EventStart(Channel channel, Slot slot) {
  if (channel == Channel::A) {
    EventStartA(static_cast<uint32_t>(slot));
  } else if (channel == Channel::B) {
    EventStartB(static_cast<uint32_t>(slot));
  } else if (channel == Channel::C) {
    EventStartC(static_cast<uint32_t>(slot));
  } else if (channel == Channel::D) {
    EventStartD(static_cast<uint32_t>(slot));
  }
}

void CmsisView::EventStop(Channel channel, Slot slot) {
  if (channel == Channel::A) {
    EventStopA(static_cast<uint32_t>(slot));
  } else if (channel == Channel::B) {
    EventStopB(static_cast<uint32_t>(slot));
  } else if (channel == Channel::C) {
    EventStopC(static_cast<uint32_t>(slot));
  } else if (channel == Channel::D) {
    EventStopD(static_cast<uint32_t>(slot));
  }
}

void CmsisView::RecordData(uint32_t id, const void* data, uint32_t len) {
  EventRecordData(id, data, len);
}

void CmsisView::TxData() {}

#else
// GCC 编译
CmsisView::CmsisView() {}

void CmsisView::Init() {}

void CmsisView::Handle() {}

void CmsisView::Stop() {}

void CmsisView::EventStart(Channel channel, Slot slot) {}

void CmsisView::EventStop(Channel channel, Slot slot) {}

void CmsisView::RecordData(uint32_t id, const void* data, uint32_t len) {}

void CmsisView::TxData() {}
#endif
