// energy_buff/buff_detector.hpp
// 能量机关检测器（简化模板版）: 灰度二值化 → 轮廓筛选灯条 → 大小符判定 → 打击点估计
// 传统 CV 实现，检测算法留有清晰扩展点（见 README「你需要做的改动」）
#pragma once

#include <opencv2/core.hpp>

#include <vector>

namespace energy_buff
{

// 可调参数（与 buff.yaml / declare_parameter 一一对应）
struct BuffParams
{
  int binary_thres{200};            // 灰度二值化阈值 (0~255)
  double min_area{50.0};            // 灯条候选最小面积 (像素^2)
  double max_area{20000.0};         // 灯条候选最大面积 (像素^2)
  double min_aspect{3.0};           // 长宽比下限 (长边/短边)
  double max_aspect{15.0};          // 长宽比上限
  int buff_mode{0};                 // 0=自动判定 1=强制小符 2=强制大符
  double hit_offset_ratio{0.35};    // 打击点沿长轴偏移比例 (×长轴长度)
  double confidence_area_ref{2000.0};  // 置信度面积参考值 (像素^2)
  bool debug{false};                // 是否绘制调试图
};

// 单帧检测结果
struct BuffResult
{
  bool valid{false};      // 本帧是否得到有效检测
  int buff_type{0};       // 0=小符 1=大符
  float hit_x{0.f};       // 打击点像素坐标 u
  float hit_y{0.f};       // 打击点像素坐标 v
  float confidence{0.f};  // 0~1
};

// 筛选后的灯条候选
struct LightBarCandidate
{
  cv::RotatedRect rect;  // minAreaRect 外接矩形
  double area{0.0};      // 轮廓面积
};

class BuffDetector
{
public:
  explicit BuffDetector(const BuffParams & params);

  // 检测入口: 输入 BGR 或灰度图; debug 非空且参数 debug=true 时绘制调试图
  BuffResult detect(const cv::Mat & src, cv::Mat * debug_image = nullptr) const;

  const BuffParams & params() const {return params_;}
  void setParams(const BuffParams & p) {params_ = p;}

private:
  // 灰度 → 高阈值二值化 → findContours → 面积/长宽比筛选
  std::vector<LightBarCandidate> findLightBars(
    const cv::Mat & gray, const cv::Mat & binary, cv::Mat * debug_image) const;

  // 大小符判定: 0=自动 1=强制小符 2=强制大符
  int classifyBuffType(const std::vector<LightBarCandidate> & bars, const cv::Size & img_size) const;

  // 打击点估计: 最大亮区 minAreaRect 中心沿长轴偏移（小符直接用中心）
  cv::Point2f estimateHitPoint(
    const LightBarCandidate & main_bar, int buff_type, const cv::Size & img_size) const;

  BuffParams params_;
};

}  // namespace energy_buff
