#ifndef LEG_INERTIA_TABLE_H
#define LEG_INERTIA_TABLE_H

// 腿组件绕髋关节的转动惯量查找表 (相似连杆构型, 各机型共用).
//   数据源: calc/param/*_legInertia.csv (l,x,y,I), 由 SolidWorks/MATLAB 导出。
//   - l : 腿长 (原始单位 mm, 此处已转为 m)
//   - I : 腿组件(大腿+小腿+膝连杆, 不含轮)绕髋关节 z 轴的转动惯量
//         (原始单位 g·mm², 此处已转为 kg·m²)
//   轮子视为末端点质量, 其惯量 m_w·l² 在使用处单独叠加, 不含在本表内。
//
// 用法: LegInertiaTable::interp(l)  -> 线性插值得到 I_leg(l) [kg·m²]
//       LegInertiaTable::interpDeriv(l) -> dI_leg/dl [kg·m²/m] (备用)

namespace leg_inertia_table {

// 表长
constexpr int kNumPoints = 20;

// 腿长采样点 (m), 单调递增
constexpr float kLegLength[kNumPoints] = {
    0.1101f, 0.13381f, 0.15293f, 0.17181f, 0.19221f,
    0.20625f, 0.22877f, 0.24212f, 0.26191f, 0.27832f,
    0.29763f, 0.31338f, 0.33156f, 0.34357f, 0.35509f,
    0.36745f, 0.37224f, 0.38567f, 0.39981f, 0.40764f};

// 对应的腿组件绕髋惯量 (kg·m²) = CSV 的 I(g·mm²) * 1e-9
constexpr float kLegInertia[kNumPoints] = {
    0.027317199f, 0.029527232f, 0.031621590f, 0.033965160f, 0.036803419f,
    0.038942184f, 0.042687877f, 0.045091267f, 0.048907036f, 0.052298870f,
    0.056555695f, 0.060237649f, 0.064726836f, 0.067830069f, 0.070914361f,
    0.074333024f, 0.075689048f, 0.079586518f, 0.083841374f, 0.086261914f};

// 线性插值 I_leg(l). 超出表范围时钳位到端点值.
inline float interp(float l) {
  if (l <= kLegLength[0]) return kLegInertia[0];
  if (l >= kLegLength[kNumPoints - 1]) return kLegInertia[kNumPoints - 1];
  // 表较短(20点), 线性扫描即可; 1kHz 下开销可忽略
  int i = 0;
  while (i < kNumPoints - 1 && l > kLegLength[i + 1]) {
    ++i;
  }
  const float t =
      (l - kLegLength[i]) / (kLegLength[i + 1] - kLegLength[i]);
  return kLegInertia[i] + t * (kLegInertia[i + 1] - kLegInertia[i]);
}

// 分段斜率 dI_leg/dl (kg·m²/m). 端点外返回 0.
inline float interpDeriv(float l) {
  if (l <= kLegLength[0] || l >= kLegLength[kNumPoints - 1]) return 0.f;
  int i = 0;
  while (i < kNumPoints - 1 && l > kLegLength[i + 1]) {
    ++i;
  }
  return (kLegInertia[i + 1] - kLegInertia[i]) /
         (kLegLength[i + 1] - kLegLength[i]);
}

}  // namespace leg_inertia_table

#endif  // LEG_INERTIA_TABLE_H
