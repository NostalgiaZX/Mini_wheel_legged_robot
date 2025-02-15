//
// Created by yixin on 2023/2/5.
//

//// -------------------------------------------------------------------------
//// UI version 3.7.1

#include "base/referee_comm/referee_ui.h"
#include <stdarg.h>
#include <cstring>
#include <string>
#include "base/common/crc.h"
#include "base/referee_comm/referee_comm.h"

extern UI ui;

#ifdef UI_TEST_ON_COMPUTER
#include "UI.h"
#include "main.h"
#define ui UI::ui
#endif

//// -----------------------USER CODE END HERE----------------------------
//// UI version 3.7.1

bool compareGraphicData(graphic_data_struct_t gd1, graphic_data_struct_t gd2) {
  bool r = true;
  if (gd1.color != gd2.color || gd1.start_angle != gd2.start_angle ||
      gd1.end_angle != gd2.end_angle || gd1.width != gd2.width ||
      gd1.start_x != gd2.start_x || gd1.start_y != gd2.start_y ||
      gd1.end_x != gd2.end_x || gd1.end_y != gd2.end_y ||
      gd1.radius != gd2.radius || gd1.layer != gd2.layer)
    r = false;
  return r;
}

UIPoint polar2Point(UIPolarVec vec) {
  int16_t x = cosf(vec.theta) * vec.r;
  int16_t y = sinf(vec.theta) * vec.r;
  return {x, y};
};

Circle::Circle(const char graphic_name[3], u8 layer, Color color, u8 width,
               u16 center_x, u16 center_y, u16 radius) {
  graph_data_.graphic_name[0] = graphic_name[0];
  graph_data_.graphic_name[1] = graphic_name[1];
  graph_data_.graphic_name[2] = graphic_name[2];
  graph_data_.operate_type = NO_OPERATE;
  graph_data_.graphic_type = CIRCLE;
  graph_data_.layer = layer;
  graph_data_.color = color;
  graph_data_.width = width;
  graph_data_.start_x = center_x;
  graph_data_.start_y = center_y;
  graph_data_.radius = radius;
}

Rect::Rect(const char graphic_name[3], u8 layer, Color color, u8 width, u16 x1,
           u16 y1, u16 x2, u16 y2) {
  graph_data_.graphic_name[0] = graphic_name[0];
  graph_data_.graphic_name[1] = graphic_name[1];
  graph_data_.graphic_name[2] = graphic_name[2];
  graph_data_.operate_type = NO_OPERATE;
  graph_data_.graphic_type = RECT;
  graph_data_.layer = layer;
  graph_data_.color = color;
  graph_data_.width = width;
  graph_data_.start_x = x1;
  graph_data_.start_y = y1;
  graph_data_.end_x = x2;
  graph_data_.end_y = y2;
}

Line::Line(const char graphic_name[3], u8 layer, Color color, u8 width, u16 x1,
           u16 y1, u16 x2, u16 y2) {
  graph_data_.graphic_name[0] = graphic_name[0];
  graph_data_.graphic_name[1] = graphic_name[1];
  graph_data_.graphic_name[2] = graphic_name[2];
  graph_data_.operate_type = NO_OPERATE;
  graph_data_.graphic_type = LINE;
  graph_data_.layer = layer;
  graph_data_.color = color;
  graph_data_.width = width;
  graph_data_.start_x = x1;
  graph_data_.start_y = y1;
  graph_data_.end_x = x2;
  graph_data_.end_y = y2;
}

Ellipse::Ellipse(const char graphic_name[3], u8 layer, Color color, u8 width,
                 u16 center_x, u16 center_y, u16 ax, u16 ay) {
  graph_data_.graphic_name[0] = graphic_name[0];
  graph_data_.graphic_name[1] = graphic_name[1];
  graph_data_.graphic_name[2] = graphic_name[2];
  graph_data_.operate_type = NO_OPERATE;
  graph_data_.graphic_type = ELLIPSE;
  graph_data_.layer = layer;
  graph_data_.color = color;
  graph_data_.width = width;
  graph_data_.start_x = center_x;
  graph_data_.start_y = center_y;
  graph_data_.end_x = ax;
  graph_data_.end_y = ay;
}

Arc::Arc(const char graphic_name[3], u8 layer, Color color, u8 width,
         u16 center_x, u16 center_y, u16 ax, u16 ay, u16 angle_st,
         u16 angle_ed) {
  graph_data_.graphic_name[0] = graphic_name[0];
  graph_data_.graphic_name[1] = graphic_name[1];
  graph_data_.graphic_name[2] = graphic_name[2];
  graph_data_.operate_type = NO_OPERATE;
  graph_data_.graphic_type = ARC;
  graph_data_.layer = layer;
  graph_data_.color = color;
  graph_data_.width = width;
  graph_data_.start_x = center_x;
  graph_data_.start_y = center_y;
  graph_data_.end_x = ax;
  graph_data_.end_y = ay;
  graph_data_.start_angle = angle_st;
  graph_data_.end_angle = angle_ed;
}

IntNum::IntNum(const char graphic_name[3], u8 layer, Color color, u8 width,
               u8 size, u16 x, u16 y, int32_t num) {
  graph_data_.graphic_name[0] = graphic_name[0];
  graph_data_.graphic_name[1] = graphic_name[1];
  graph_data_.graphic_name[2] = graphic_name[2];
  graph_data_.operate_type = NO_OPERATE;
  graph_data_.graphic_type = INT;
  graph_data_.layer = layer;
  graph_data_.color = color;
  graph_data_.width = width;
  graph_data_.start_angle = size;
  graph_data_.start_x = x;
  graph_data_.start_y = y;
  graph_data_.end_y = num >> 21;
  graph_data_.end_x = (num >> 10) & 0x07ff;
  graph_data_.radius = num & 0x03ff;
}

FloatNum::FloatNum(const char graphic_name[3], u8 layer, Color color, u8 width,
                   u8 size, u8 effective_digit, u16 x, u16 y, float num) {
  auto num_times_1000 = (uint32_t)(num * 1000);
  graph_data_.graphic_name[0] = graphic_name[0];
  graph_data_.graphic_name[1] = graphic_name[1];
  graph_data_.graphic_name[2] = graphic_name[2];
  graph_data_.operate_type = NO_OPERATE;
  graph_data_.graphic_type = FLOAT;
  graph_data_.layer = layer;
  graph_data_.color = color;
  graph_data_.width = width;
  graph_data_.start_angle = size;
  graph_data_.end_angle = effective_digit;
  graph_data_.start_x = x;
  graph_data_.start_y = y;
  graph_data_.end_y = num_times_1000 >> 21;
  graph_data_.end_x = (num_times_1000 >> 10) & 0x07ff;
  graph_data_.radius = (num_times_1000) & 0x03ff;
}

/**
 ******************************************************************************
 * @brief  Draw a string no more than 30 characters
 * @note   This string can only be drawn by data ID "0x0110", though formatted
 *         output is supported, using this function will waste precious 10hz
 *limit
 ******************************************************************************
 **/
Str::Str(const char graphic_name[3], u8 layer, Color color, u8 size, u8 len,
         u8 width, u16 x, u16 y, const char* __restrict format, ...) {
  graph_data_.graphic_name[0] = graphic_name[0];
  graph_data_.graphic_name[1] = graphic_name[1];
  graph_data_.graphic_name[2] = graphic_name[2];
  graph_data_.operate_type = NO_OPERATE;
  graph_data_.graphic_type = STRING;  // character
  graph_data_.layer = layer;
  graph_data_.color = color;
  graph_data_.start_angle = size;
  graph_data_.end_angle = len;
  graph_data_.width = width;
  graph_data_.start_x = x;
  graph_data_.start_y = y;
  graph_data_.radius = 0;
  graph_data_.end_x = 0;
  graph_data_.end_y = 0;
  content_ = new char[30];
  memset(content_, 0, 30);
  va_list args;
  va_start(args, format);
  vsprintf(content_, format, args);
  va_end(args);
}

Graph* Graph::setRelativePos(const char target[3], u16 relative_x,
                             u16 relative_y, bool if_start_point) {
  auto data = UI::getGraphData(target);
  return this->setPos(data.start_x + relative_x, data.start_y + relative_y,
                      if_start_point);
}
Graph* Graph::setRelativePos(const char target[3], uint16_t (*func1)(uint16_t),
                             uint16_t (*func2)(uint16_t), bool if_start_point) {
  auto data = UI::getGraphData(target);
  return this->setPos(func1(data.start_x), func2(data.start_y), if_start_point);
}
Graph* Graph::setFollowColor(const char name[3]) {
  auto data = ui.getGraphData(name);
  this->graph_data_.color = data.color;
  return this;
}

inline bool compareName(const unsigned char* s1, const unsigned char* s2) {
  for (int i = 0; i < 3; ++i) {
    if (s1[i] != s2[i])
      return false;
  }
  return true;
}

UI& UI::add(Graph* graph) {
  auto* node = head_;
  while (node != nullptr) {
    if (compareName(node->graph->getGraphicName(), graph->getGraphicName())) {
      // 此处如果图形原始数据发生改变则直接覆盖，且 Graph 类附带的属性则不会变化
      // 但是如果只是 Graph 类的属性发生了变化（比如改变了 priority
      // 计算规则）但是不修改图形，则此函数不会起作用
      if (compareGraphicData(node->graph->getGraphData(),
                             graph->getGraphData())) {
        // 完全一样的图形
        delete graph;
        return *this;
      }
      if (node->graph->getDrawProperty().drawn) {
        // 画过的图形，而且图形内容发生了变化，需要修改(modify)
        node->graph->setGraphData(graph->getGraphData());
        node->graph->setOperateType(MODIFY);
      }
      delete graph;
      return *this;
    }
    node = node->next;
  }
  // 没画过的图形，添加(add)
  graph->setOperateType(ADD);
  addNode(graph);

  return *this;
}

UI& UI::del(const char graphic_name[3]) {
  auto* node = head_;
  while (node != nullptr) {
    uint8_t* it_name = node->graph->getGraphicName();
    for (int i = 0; i < 3; ++i) {
      if (it_name[i] != graphic_name[i])
        break;
      if (i == 2) {
        node->graph->setOperateType(DELETE);
        return *this;
      }
    }
    node = node->next;
  }
  return *this;
}

graphic_data_struct_t UI::getGraphData(const char name[3]) {
  auto* node = ui.fineNode(name);
  if (node == nullptr) {
    return {0};
  }
  return node->graph->getGraphData();
}

/**
 * @brief add the index of elements by one
 * @param graphs
 * @param start_index
 * @param num the overall size of the list, we need this param because the
 * actual size of list is always 7, but may only need less elements note that
 * this param is not the number of element you want to move but the used size of
 * list
 */
inline void moveGraphs(GraphListNode** graphs, uint8_t start_index,
                       uint8_t num) {
  for (uint8_t i = num - 1; i >= start_index; --i) {
    graphs[i] = graphs[i - 1];
  }
}

inline uint8_t findLowestPriorityIndex(GraphListNode** graphs, uint8_t num) {
  uint8_t index = 0;
  int16_t lowest_priority = graphs[0]->graph->getThisPriority();
  for (int i = 1; i < num; ++i) {
    if (graphs[i]->graph->getThisPriority() < lowest_priority) {
      index = i;
      lowest_priority = graphs[i]->graph->getThisPriority();
    }
  }
  return index;
}

inline void insertionSort(GraphListNode* first_seven_graphs[7], uint8_t len) {
  for (int i = 1; i < len; ++i) {
    auto* tmp = first_seven_graphs[i];
    int j = i - 1;
    while (j >= 0 && first_seven_graphs[j]->graph->getThisPriority() <
                         tmp->graph->getThisPriority()) {
      first_seven_graphs[j + 1] = first_seven_graphs[j];
      j--;
    }
    first_seven_graphs[j + 1] = tmp;
  }
}

inline bool isAlreadyExistInArray(GraphListNode* node,
                                  GraphListNode* first_seven_graphs[7],
                                  uint8_t len) {
  bool r = false;
  for (int i = 0; i < len; ++i) {
    if (compareName(node->graph->getGraphicName(),
                    first_seven_graphs[i]->graph->getGraphicName())) {
      r = true;
      break;
    };
  }
  return r;
}

void UI::graphManagerHandle() {
  if (head_ == nullptr)
    return;

  static GraphListNode* first_seven_graphs[7];

  GraphListNode* node = head_;

  while (node->graph->getGraphData().graphic_type == STRING &&
         node->next != nullptr)
    node = node->next;  // 防止string把队列卡死

  uint8_t this_draw_nums =
      graph_num_ < draw_nums
          ? graph_num_
          : draw_nums;  // 节约带宽，同时避免删除操作被多次执行

  for (uint8_t i = 0; i < this_draw_nums; ++i) {
    first_seven_graphs[i] = node;
    node->graph->calcThisPriority();
    node = getCircularNextNode(
        node);  // 如果前七个全都是优先级最高的，那排序就会失效，而往往最后加入的优先级很高（最后加入的会变成head）
  }

  node = head_;

  while (node != nullptr) {
    node->graph->calcThisPriority();
    node->graph->addCountSinceLastUpdate();
    if (node->graph->getThisPriority() < 0) {
      node = node->next;
      continue;
    }  // priority 小于0不予处理

    if (isAlreadyExistInArray(node, first_seven_graphs, this_draw_nums)) {
      node = node->next;
      continue;
    }

    // 目前最小优先级的对象，用于被替换掉
    uint8_t current_lowest_id =
        findLowestPriorityIndex(first_seven_graphs, this_draw_nums);
    int16_t current_lowest_priority =
        first_seven_graphs[current_lowest_id]->graph->getThisPriority();

    if (node->graph->getThisPriority() > current_lowest_priority) {
      first_seven_graphs[current_lowest_id] = node;
      node = node->next;
      continue;
    }
    node = node->next;
  }

  insertionSort(first_seven_graphs, this_draw_nums);

#ifdef UI_TEST_ON_COMPUTER
  std::cout << "----" << std::endl;
  for (int i = 0; i < draw_nums; ++i) {
    std::cout << "id:  " << i << "  ||priority value：  "
              << (int)first_seven_graphs[i]->graph->getThisPriority()
              << "   ||name："
              << std::string(
                     reinterpret_cast<const char*>(
                         (first_seven_graphs[i]->graph->getGraphicName())),
                     3)
              << std::endl;
  }
#endif

  // 去掉结尾优先级为负数的部分
  for (int i = this_draw_nums - 1; i > 0; --i) {
    // from this_draw_nums-1 to 0, this_draw_nums is at least 1
    if (first_seven_graphs[i]->graph->getThisPriority() < 0) {
      this_draw_nums--;
    } else
      break;
  }

  // 打包数据
  for (int i = 0; i < this_draw_nums; ++i) {
    node = first_seven_graphs[i];
    if (node->graph->getGraphData().graphic_type == STRING) {
      drawStr(node->graph->getGraphData(), node->graph->getCharContent());
#ifdef UI_TEST_ON_COMPUTER
      log_graph_info(node);
#endif
      node->graph->setDrawn();
      if (node->graph->getGraphData().operate_type == DELETE) {
        delete node->graph;
        delNode(node);
        //// TODO: 防止丢包
      }
      return;
    }
  }

  for (int i = 0; i < this_draw_nums; ++i) {
    node = first_seven_graphs[i];
    //        if(i> 0 && first_seven_graphs[i] == first_seven_graphs[i-1])break;
    addGraph(node->graph->getGraphData());
#ifdef UI_TEST_ON_COMPUTER
    log_graph_info(node);
#endif
    node->graph->setDrawn();
    if (node->graph->getGraphData().operate_type == DELETE) {
      delete node->graph;
      delNode(node);
      //// TODO: 防止丢包
    }
  }
}

void UI::delAll() {
  GraphListNode* node = head_;
  while (node != nullptr) {
    GraphListNode* tmp = node;
    node = node->next;
    delete tmp->graph;
    delete tmp;
  }
  head_ = nullptr;
  graph_num_ = 0;
}

int16_t relativeStaticPriRule(const DrawProperty& state) {
  int addition = 0;
  if (state.drawn) {
    if ((state.static_content && state.operate_type != DELETE))
      return -1;
    //        if (state.content_changed) { addition +=20; }
  } else {
    addition += 20;
  }
  if (state.min_request_refresh_count - state.count_since_last_update < 30)
    // 如果全都挤到一起发送反而也会很卡，这里先分配出去一些
    addition += state.priority + (30 - state.min_request_refresh_count +
                                  state.count_since_last_update) *
                                     2;

  return state.priority + addition + state.count_since_last_update * 2;
}

int16_t defaultPriRule(const DrawProperty& state) {
  int addition = 0;

  if (state.drawn) {
    if ((state.static_content))
      return -1;
    if (state.content_changed)
      addition += 6;
  } else {
    addition += 8;
  }
  if (state.min_request_refresh_count - state.count_since_last_update < 5)
    // 如果全都挤到一起发送反而也会很卡，这里先分配出去一些
    addition += state.priority + (5 - state.min_request_refresh_count +
                                  state.count_since_last_update) *
                                     10;
  if (state.min_request_refresh_count <= state.count_since_last_update)
    addition +=
        (state.count_since_last_update - state.min_request_refresh_count + 1) *
        100000;
  return state.priority + addition + state.count_since_last_update;
}

void UI::init() {
  memset(buf, 0, sizeof(buf));
  memset(char_buf, 0, sizeof(char_buf));
}

void UI::deleteGraph(uint8_t all, uint8_t layer) {
  setHeader(8, 0x0100);

  buf[13] = (all) ? 2 : 1;
  buf[14] = layer;

  CRC16_Append(buf, 17);

#ifndef UI_TEST_ON_COMPUTER
  HAL_UART_Transmit_IT(huart, buf, 17);
#endif
}

void UI::reload() {
  // restart and clear the UI and GraphManager
  ui.deleteGraph(1, 0);
  delAll();
}

void UI::drawGraphs(uint8_t n) {
  static uint16_t cmd_id;

  memset(buf + 13 + 15 * n, 0, 120 - 13 - 15 * n);  // 清空没被图层占满的数据
  if (n >= 3 && n <= 5) {
    n = 5;
    cmd_id = 0x0103;
  } else if (n >= 6) {
    n = 7;
    cmd_id = 0x0104;
  } else
    cmd_id = 0x0100 + n;

  setHeader(15 * n + 15 - 9, cmd_id);
  CRC16_Append(buf, 15 * n + 15);

#ifndef UI_TEST_ON_COMPUTER
  HAL_UART_Transmit_IT(huart, buf, 15 * n + 15);
#endif
}

void UI::setHeader(uint16_t data_len, uint16_t cmd_id) {
  frame_head.SOF = 0xA5;
  frame_head.data_length = data_len;
  frame_head.seq = seq_;

  *(frame_head_t*)buf = frame_head;
  CRC8_Append(buf, 5);

  *(uint16_t*)(buf + 5) = 0x0301;

  data_head.data_cmi_id = cmd_id;

#ifndef UI_TEST_ON_COMPUTER
  data_head.sender_ID = referee->robot_status_.robot_id;
  data_head.receiver_ID = referee->robot_status_.robot_id + 0x0100;
#endif

  *(data_head_t*)(buf + 7) = data_head;
}

void UI::handle() {
#ifndef UI_TEST_ON_COMPUTER
  if (HAL_GetTick() - last_tick_ >= refresh_delay_) {  // 8hz
    last_tick_ = HAL_GetTick();
    // 比赛开始前会自动重新加载一次，防止操作手清空ui或者忘记登录之类的
    if (!first_game_start_flag_ && referee->game_status_.game_progress >= 2) {
      first_game_start_flag_ = true;
      reload();
    }
    for (int i = 0; i < ui_func_num; i++) {
      ui_func[i].decodingFunction();
    }
#else
  for (auto& i : ui_func) {
    i.decodingFunction();
  }
#endif

    graph_n_ = 0;
    graphManagerHandle();
    if (++seq_ >= 100)
      seq_ = 1;
    if (graph_n_ > 0)
      drawGraphs(graph_n_);

#ifndef UI_TEST_ON_COMPUTER
  }
#endif
}

void UI::clearGraphBuffer() {
  memset(buf + 13, 0, 120 - 13);
  graph_n_ = 0;
}

void UI::addGraph(graphic_data_struct_t graph) {
  *(graphic_data_struct_t*)(buf + 13 + 15 * graph_n_++) = graph;
}

void UI::drawStr(graphic_data_struct_t g_data, char content[30]) {
  //    printf(content);
  setHeader(51, 0x0110);
  *(graphic_data_struct_t*)(buf + 13) = g_data;
  memcpy(buf + 28, content, 30);
  CRC16_Append(buf, 60);
#ifndef UI_TEST_ON_COMPUTER
  HAL_UART_Transmit_IT(huart, buf, 60);
#endif
  graph_n_ = 0;
}
//// UI version 3.7.1
