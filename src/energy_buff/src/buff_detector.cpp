// energy_buff/buff_detector.cpp
// 能量机关检测器（简化模板版）实现 —— 传统 CV 流程，算法细节见头文件注释与 README
#include "energy_buff/buff_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace energy_buff
{

namespace
{
// 长宽比: 长边/短边（短边过小视为退化矩形，返回 0）
double rectAspect(const cv::RotatedRect & r)
{
  const double w = r.size.width;
  const double h = r.size.height;
  const double short_side = std::min(w, h);
  if (short_side < 1e-3) {
    return 0.0;
  }
  return std::max(w, h) / short_side;
}

// 长轴方向单位向量（符号已归一化，使长轴方向的 x 分量非负，保证结果确定）
cv::Point2f longAxisDir(const cv::RotatedRect & r)
{
  // OpenCV minAreaRect: angle 对应 width 方向
  const double long_angle_deg =
    (r.size.width >= r.size.height) ? r.angle : (r.angle + 90.0);
  const double rad = long_angle_deg * CV_PI / 180.0;
  cv::Point2f dir(static_cast<float>(std::cos(rad)), static_cast<float>(std::sin(rad)));
  // 统一符号，避免同一帧内方向跳变
  if (dir.x < 0.f || (std::abs(dir.x) < 1e-6f && dir.y < 0.f)) {
    dir = -dir;
  }
  return dir;
}
}  // namespace

BuffDetector::BuffDetector(const BuffParams & params)
: params_(params)
{
}

BuffResult BuffDetector::detect(const cv::Mat & src, cv::Mat * debug_image) const
{
  BuffResult result;
  if (src.empty()) {
    return result;
  }

  // 1) 灰度化（能量机关为中立灰色、按灰度处理即可，见 README）
  cv::Mat gray;
  if (src.channels() == 1) {
    gray = src;
  } else {
    cv::cvtColor(src, gray, cv::COLOR_BGR2GRAY);
  }

  // 2) 高阈值二值化（灯条高亮）
  cv::Mat binary;
  cv::threshold(gray, binary, params_.binary_thres, 255, cv::THRESH_BINARY);

  // 3) 轮廓提取 + 面积/长宽比筛选
  // 扩展点: 可在此加入形态学开运算去噪、按长轴方向/亮条平行度进一步过滤
  const std::vector<LightBarCandidate> bars = findLightBars(gray, binary, debug_image);

  // 调试图基底: 无论是否检出都绘制（无检出时也发布, 便于现场调 binary_thres）
  const bool draw_debug = (debug_image != nullptr && params_.debug);
  if (draw_debug) {
    if (src.channels() == 1) {
      cv::cvtColor(src, *debug_image, cv::COLOR_GRAY2BGR);
    } else {
      *debug_image = src.clone();
    }
    // 二值图缩略叠加（左下角），方便观察阈值是否合适
    cv::Mat bin_small;
    cv::resize(binary, bin_small, cv::Size(), 0.25, 0.25);
    cv::Mat bin_bgr;
    cv::cvtColor(bin_small, bin_bgr, cv::COLOR_GRAY2BGR);
    const int w = bin_bgr.cols, h = bin_bgr.rows;
    if (w < debug_image->cols && h < debug_image->rows) {
      bin_bgr.copyTo((*debug_image)(cv::Rect(0, debug_image->rows - h, w, h)));
    }
  }

  if (bars.empty()) {
    // 本帧无有效检测; 调试模式下标注 NO BAR
    if (draw_debug) {
      cv::putText(
        *debug_image, "NO BAR", cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
        cv::Scalar(0, 0, 255), 2);
    }
    return result;
  }

  // 4) 大小符判定
  const int buff_type = classifyBuffType(bars, src.size());

  // 5) 打击点估计 + 置信度
  // 找面积最大的亮区作为主目标
  const LightBarCandidate & main_bar = *std::max_element(
    bars.begin(), bars.end(),
    [](const LightBarCandidate & a, const LightBarCandidate & b) {return a.area < b.area;});

  const cv::Point2f hit = estimateHitPoint(main_bar, buff_type, src.size());

  result.valid = true;
  result.buff_type = buff_type;
  result.hit_x = hit.x;
  result.hit_y = hit.y;
  // 置信度: 最大亮区面积归一化并 clamp 到 [0, 1]
  const double conf = params_.confidence_area_ref > 1e-6 ?
    main_bar.area / params_.confidence_area_ref : 0.0;
  result.confidence = static_cast<float>(std::clamp(conf, 0.0, 1.0));

  // 6) 调试图绘制（基底已在上方生成, 此处叠加候选框与打击点）
  if (draw_debug) {
    for (const auto & bar : bars) {
      // 画外接旋转矩形
      cv::Point2f pts[4];
      bar.rect.points(pts);
      for (int i = 0; i < 4; ++i) {
        cv::line(*debug_image, pts[i], pts[(i + 1) % 4], cv::Scalar(0, 255, 0), 2);
      }
    }
    // 主亮区标蓝，打击点标红
    cv::Point2f pts[4];
    main_bar.rect.points(pts);
    for (int i = 0; i < 4; ++i) {
      cv::line(*debug_image, pts[i], pts[(i + 1) % 4], cv::Scalar(255, 0, 0), 2);
    }
    cv::circle(*debug_image, hit, 6, cv::Scalar(0, 0, 255), -1);
    char buf[64];
    std::snprintf(
      buf, sizeof(buf), "%s conf=%.2f n=%zu",
      buff_type == 1 ? "BIG" : "SMALL", result.confidence, bars.size());
    cv::putText(
      *debug_image, buf, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8,
      cv::Scalar(0, 255, 255), 2);
  }

  return result;
}

std::vector<LightBarCandidate> BuffDetector::findLightBars(
  const cv::Mat & /*gray*/, const cv::Mat & binary, cv::Mat * /*debug_image*/) const
{
  std::vector<LightBarCandidate> bars;

  // findContours 要求可写输入
  cv::Mat bin = binary.clone();
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(bin, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  for (const auto & contour : contours) {
    // 扩展点: 可结合轮廓周长、矩形度、多亮条平行约束进一步剔除误检
    const double area = cv::contourArea(contour);
    if (area < params_.min_area || area > params_.max_area) {
      continue;
    }
    if (contour.size() < 5) {
      continue;  // 点数太少无法拟合稳定旋转矩形
    }
    const cv::RotatedRect rect = cv::minAreaRect(contour);
    const double aspect = rectAspect(rect);
    if (aspect < params_.min_aspect || aspect > params_.max_aspect) {
      continue;
    }
    bars.push_back(LightBarCandidate{rect, area});
  }
  return bars;
}

int BuffDetector::classifyBuffType(
  const std::vector<LightBarCandidate> & bars, const cv::Size & img_size) const
{
  // 强制模式
  if (params_.buff_mode == 1) {
    return 0;  // 小符
  }
  if (params_.buff_mode == 2) {
    return 1;  // 大符
  }

  // 自动模式: 2+ 个长条状亮区且整体分布跨越图像较大范围 → 大符；否则小符
  // 扩展点: 官方规则下大符扇叶几何/旋转中心检测可替换本启发式
  if (bars.size() < 2) {
    return 0;
  }
  float min_x = 1e9f, max_x = -1e9f, min_y = 1e9f, max_y = -1e9f;
  for (const auto & bar : bars) {
    const cv::Point2f c = bar.rect.center;
    min_x = std::min(min_x, c.x);
    max_x = std::max(max_x, c.x);
    min_y = std::min(min_y, c.y);
    max_y = std::max(max_y, c.y);
  }
  const float span_x = max_x - min_x;
  const float span_y = max_y - min_y;
  // 跨越阈值: 中心分布范围超过图像短边的 30%（横向或纵向）
  const float thresh = 0.3f * static_cast<float>(std::min(img_size.width, img_size.height));
  const bool spans_large = (span_x > thresh) || (span_y > thresh);
  return spans_large ? 1 : 0;
}

cv::Point2f BuffDetector::estimateHitPoint(
  const LightBarCandidate & main_bar, int buff_type, const cv::Size & img_size) const
{
  const cv::Point2f center = main_bar.rect.center;

  // 小符: 静止，直接用亮区中心
  if (buff_type == 0) {
    return center;
  }

  // 大符: 中心沿长轴偏移 hit_offset_ratio × 长轴长度
  const double long_len = std::max(main_bar.rect.size.width, main_bar.rect.size.height);
  cv::Point2f dir = longAxisDir(main_bar.rect);

  // 符号选择: 指向远离图像中心的一端（近似"叶片远端打击点"）。
  // 扩展点: 实际打击点定义以官方规则文档为准，需按标定修正方向与偏移量。
  const cv::Point2f img_center(
    img_size.width * 0.5f, img_size.height * 0.5f);
  const cv::Point2f to_out = center - img_center;
  if (dir.x * to_out.x + dir.y * to_out.y < 0.f) {
    dir = -dir;
  }

  const float offset = static_cast<float>(params_.hit_offset_ratio * long_len);
  return center + dir * offset;
}

}  // namespace energy_buff
