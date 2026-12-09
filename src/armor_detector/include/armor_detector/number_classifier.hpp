// armor_detector/number_classifier.hpp
// 传统路径可选数字分类器: 装甲板数字区域透视变换 20x28 灰度 → MLP ONNX → softmax
// 模型文件不存在时 number 恒为 0 (未知), 检测流程继续 (不中断)
#pragma once

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>

#include <cstdint>
#include <string>

#include "armor_detector/detector.hpp"  // Armor (共享类型)

namespace armor_detector
{

class NumberClassifier
{
public:
  // model_path 为空/文件不存在/加载失败 → loaded()=false, 后续 classify 恒返回 0
  NumberClassifier(const std::string & model_path, double threshold);

  bool loaded() const {return loaded_;}
  double threshold() const {return threshold_;}

  // 由四角点透视变换提取数字 ROI (20x28 单通道灰度, 值域 0~255)
  // 成功返回非空图, 失败返回空 Mat
  static cv::Mat extractNumberImage(const cv::Mat & bgr, const Armor & armor);

  // 分类: 返回 Armor.number (1~8); 置信度不足或模型不可用返回 0
  // 同时把 number_img 写入 armor 便于调试图观察 (net_ 内部状态可变, 故非 const)
  uint8_t classify(const cv::Mat & bgr, Armor & armor);

private:
  cv::dnn::Net net_;
  double threshold_{0.7};
  bool loaded_{false};
};

}  // namespace armor_detector
