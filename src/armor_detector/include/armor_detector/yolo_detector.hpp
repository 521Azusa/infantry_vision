// armor_detector/yolo_detector.hpp
// YOLO 粗定位: cv::dnn::readNetFromONNX 加载模型, letterbox 到 640x640 推理,
// 支持标准 YOLOv5/v8 输出 [1,N,5+nc] (xywh+obj+classes) 及其转置排布 [1,5+nc,N]
#pragma once

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>

#include <string>
#include <vector>

namespace armor_detector
{

// 单个粗定位框 (原图像素坐标)
struct CoarseBox
{
  cv::Rect2f box;   // xywh 框 (已映射回原图, 已裁剪到图像内)
  float confidence; // 置信度 (conf_thres 之上)
  int class_id;     // 类别 0~9: 0-4 蓝方 hero/sentry/infantry/outpost/base, 5-9 同序红方
};

class YoloDetector
{
public:
  YoloDetector() = default;

  // 加载 ONNX 模型; 失败 (文件不存在/解析失败) 返回 false, 调用方回退传统路径
  bool load(const std::string & model_path, double conf_thres, double nms_thres);

  bool loaded() const {return loaded_;}

  // 推理: 输入 BGR 图, 输出原图坐标系下的粗定位框 (net_ 内部状态可变, 故非 const)
  std::vector<CoarseBox> detect(const cv::Mat & bgr);

private:
  // letterbox: 等比缩放 + 灰边 (114) 填充到 640x640, 记录缩放/填充供坐标还原
  cv::Mat letterbox(const cv::Mat & bgr, float & scale, float & pad_x, float & pad_y) const;

  // 解析网络输出 [1,N,5+nc] / [1,5+nc,N] / [1,N,4+nc] / [1,4+nc,N] → 候选框
  // nc 预期为 10 (类别表 0~9); 其他通道数按 5+nc 兜底解析并告警一次
  std::vector<CoarseBox> parseOutput(
    const cv::Mat & output, float scale, float pad_x, float pad_y, int img_w, int img_h) const;

  cv::dnn::Net net_;
  bool loaded_{false};
  double conf_thres_{0.25};
  double nms_thres_{0.45};

  static constexpr int kInputSize = 640;  // letterbox 输入边长
  static constexpr int kNumClasses = 10;  // 类别表 0~9
  mutable bool warned_layout_{false};     // 输出排布告警只打一次
};

}  // namespace armor_detector
