// armor_detector/number_classifier.cpp
// 传统路径可选数字分类器实现: 透视变换 20x28 灰度 → MLP ONNX → softmax → number
#include "armor_detector/number_classifier.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace armor_detector
{

NumberClassifier::NumberClassifier(const std::string & model_path, double threshold)
: threshold_(threshold)
{
  if (model_path.empty()) {
    return;  // 未配置模型: number 恒为 0, 流程继续
  }
  try {
    net_ = cv::dnn::readNetFromONNX(model_path);
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    loaded_ = true;
  } catch (const cv::Exception & e) {
    std::fprintf(stderr, "[NumberClassifier] ONNX 加载失败: %s (%s)\n", model_path.c_str(),
                 e.what());
    loaded_ = false;
  }
}

cv::Mat NumberClassifier::extractNumberImage(const cv::Mat & bgr, const Armor & armor)
{
  if (armor.corners.size() != 4 || bgr.empty()) {
    return cv::Mat();
  }

  // 与 Ericsii/rm_auto_aim 一致的透视变换参数:
  // 目标画布高度 28, 两端各留 12px 灯条区, 数字区居中裁 20x28
  const int light_length = 12;
  const int warp_height = 28;
  const int small_warp_width = 32;   // 小装甲数字区
  const int large_warp_width = 54;   // 大装甲数字区
  const cv::Size roi_size(20, 28);

  const int top_light_y = (warp_height - light_length) / 2 - 1;
  const int bottom_light_y = top_light_y + light_length;
  const int warp_width = (armor.type == 1) ? large_warp_width : small_warp_width;

  // 源四角点顺序 TL,TR,BR,BL (与 armor.corners 一致)
  const cv::Point2f src[4] = {
    armor.corners[0], armor.corners[1], armor.corners[2], armor.corners[3]};
  // 目标 (正立): 灯条上端点 → 画布 y=top_light_y, 下端点 → y=bottom_light_y;
  // 左灯条映射到画布左边缘, 右灯条映射到右边缘 (灯条区随后被居中裁剪去掉)
  const cv::Point2f dst[4] = {
    cv::Point2f(0.f, static_cast<float>(top_light_y)),
    cv::Point2f(static_cast<float>(warp_width - 1), static_cast<float>(top_light_y)),
    cv::Point2f(static_cast<float>(warp_width - 1), static_cast<float>(bottom_light_y)),
    cv::Point2f(0.f, static_cast<float>(bottom_light_y))};

  cv::Mat warped;
  const cv::Mat M = cv::getPerspectiveTransform(src, dst);
  cv::warpPerspective(bgr, warped, M, cv::Size(warp_width, warp_height));

  // 居中裁剪 20x28 数字区
  const int x_off = (warp_width - roi_size.width) / 2;
  cv::Mat roi = warped(cv::Rect(x_off, 0, roi_size.width, roi_size.height));

  // 转灰度 (分类器输入为单通道)
  cv::Mat gray;
  if (roi.channels() == 1) {
    gray = roi;
  } else {
    cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);
  }
  return gray;
}

uint8_t NumberClassifier::classify(const cv::Mat & bgr, Armor & armor)
{
  armor.number_img = extractNumberImage(bgr, armor);
  if (!loaded_ || armor.number_img.empty()) {
    return 0;  // 模型不可用或提取失败: number=0, 检测流程继续
  }

  // 归一化 0~1 → blob (NCHW, 单通道 20x28)
  cv::Mat image;
  armor.number_img.convertTo(image, CV_32F, 1.0 / 255.0);
  cv::Mat blob;
  cv::dnn::blobFromImage(image, blob);

  try {
    net_.setInput(blob);
    cv::Mat outputs = net_.forward();
    // softmax
    cv::Mat flat = outputs.reshape(1, 1);
    double max_prob = 0.0;
    cv::minMaxLoc(flat, nullptr, &max_prob);
    cv::Mat softmax_prob;
    cv::exp(flat - max_prob, softmax_prob);
    const double sum = cv::sum(softmax_prob)[0];
    softmax_prob /= sum;

    double confidence = 0.0;
    cv::Point class_id;
    cv::minMaxLoc(softmax_prob, nullptr, &confidence, nullptr, &class_id);
    const int label_id = class_id.x;

    // 类别顺序约定: index i → 数字 i+1 ("1".."8"), 其余 (negative 等) → 0
    // 用户自训模型的 label 顺序需与之一致 (见 README)
    if (confidence < threshold_ || label_id < 0 || label_id >= 8) {
      return 0;
    }
    armor.number = static_cast<uint8_t>(label_id + 1);
    return armor.number;
  } catch (const cv::Exception & e) {
    std::fprintf(stderr, "[NumberClassifier] forward 失败: %s\n", e.what());
    return 0;
  }
}

}  // namespace armor_detector
