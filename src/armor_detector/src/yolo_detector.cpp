// armor_detector/yolo_detector.cpp
// YOLO ONNX 粗定位实现: letterbox → blob → forward → 解析 [1,N,5+nc] → NMS
#include "armor_detector/yolo_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace armor_detector
{

namespace
{
// NMS (cv::dnn::NMSBoxes 需要整数框, 这里做四舍五入)
void nmsFilter(std::vector<CoarseBox> & dets, float iou_thres)
{
  std::vector<cv::Rect> rects;
  std::vector<float> scores;
  rects.reserve(dets.size());
  scores.reserve(dets.size());
  for (const auto & d : dets) {
    rects.emplace_back(
      static_cast<int>(std::lround(d.box.x)), static_cast<int>(std::lround(d.box.y)),
      static_cast<int>(std::lround(d.box.width)), static_cast<int>(std::lround(d.box.height)));
    scores.push_back(d.confidence);
  }
  std::vector<int> indices;
  cv::dnn::NMSBoxes(rects, scores, 0.0f, iou_thres, indices);  // conf 已在上游过滤
  std::vector<CoarseBox> kept;
  kept.reserve(indices.size());
  for (int idx : indices) {
    kept.push_back(dets[idx]);
  }
  dets.swap(kept);
}
}  // namespace

bool YoloDetector::load(const std::string & model_path, double conf_thres, double nms_thres)
{
  loaded_ = false;
  conf_thres_ = conf_thres;
  nms_thres_ = nms_thres;
  if (model_path.empty()) {
    return false;
  }
  try {
    net_ = cv::dnn::readNetFromONNX(model_path);
    // 仅用 CPU 后端 (环境无 OpenVINO/TensorRT)
    net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    loaded_ = true;
  } catch (const cv::Exception & e) {
    // 调用方 (Detector/节点) 负责打 WARN 并回退传统路径
    std::fprintf(stderr, "[YoloDetector] ONNX 加载失败: %s (%s)\n", model_path.c_str(), e.what());
    loaded_ = false;
  }
  return loaded_;
}

cv::Mat YoloDetector::letterbox(const cv::Mat & bgr, float & scale, float & pad_x,
                                float & pad_y) const
{
  const float w = static_cast<float>(bgr.cols);
  const float h = static_cast<float>(bgr.rows);
  scale = std::min(static_cast<float>(kInputSize) / w, static_cast<float>(kInputSize) / h);
  const int new_w = static_cast<int>(std::lround(w * scale));
  const int new_h = static_cast<int>(std::lround(h * scale));
  pad_x = (kInputSize - new_w) / 2.f;
  pad_y = (kInputSize - new_h) / 2.f;

  cv::Mat resized;
  cv::resize(bgr, resized, cv::Size(new_w, new_h));
  // 灰边填充 114 (ultralytics 约定)
  cv::Mat canvas(kInputSize, kInputSize, CV_8UC3, cv::Scalar(114, 114, 114));
  resized.copyTo(canvas(cv::Rect(static_cast<int>(pad_x), static_cast<int>(pad_y), new_w, new_h)));
  return canvas;
}

std::vector<CoarseBox> YoloDetector::parseOutput(const cv::Mat & output, float scale,
                                                  float pad_x, float pad_y, int img_w,
                                                  int img_h) const
{
  std::vector<CoarseBox> dets;
  if (output.dims != 3 || output.size[0] != 1) {
    return dets;
  }
  int a = output.size[1];
  int b = output.size[2];
  // 统一成行=候选数 N, 列=通道数 C:
  //   YOLOv5 排布 [1,N,5+nc] → a>b 直接用
  //   YOLOv8 排布 [1,4+nc,N] → a<b 转置
  const bool transpose = (a < b);
  const int n = transpose ? b : a;
  const int c = transpose ? a : b;
  if (c < 5) {
    return dets;
  }

  // 通道数解析: 预期 nc=10 → v5 布局 5+10=15 (含 obj), v8 布局 4+10=14 (无 obj)
  // 其他通道数按 5+nc 兜底 (nc = c-5), 只告警一次
  bool has_obj = true;
  int nc = kNumClasses;
  if (c == 4 + kNumClasses) {
    has_obj = false;  // v8 布局
  } else if (c == 5 + kNumClasses) {
    has_obj = true;   // v5 布局
  } else {
    if (!warned_layout_) {
      warned_layout_ = true;
      std::fprintf(stderr,
                   "[YoloDetector] 输出通道数 %d 与预期 %d(v8)/%d(v5) 不符, 按 5+nc 解析\n",
                   c, 4 + kNumClasses, 5 + kNumClasses);
    }
    nc = c - 5;
    has_obj = true;
    if (nc <= 0) {
      return dets;
    }
  }

  // 行步长 (字节→元素): 按 step[1] 取, 兼容非连续内存
  const cv::Mat flat = output.isContinuous() ? output : output.clone();
  const float * data = flat.ptr<float>();
  const size_t row_stride = static_cast<size_t>(flat.step[1] / sizeof(float));

  std::vector<CoarseBox> candidates;
  candidates.reserve(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    const float * row = data + static_cast<size_t>(i) * row_stride;
    const float cx = row[0];
    const float cy = row[1];
    const float bw = row[2];
    const float bh = row[3];

    // 置信度: v5 = obj * max(cls), v8 = max(cls) (导出的 ONNX 已含 sigmoid)
    float best_cls_score = 0.f;
    int best_cls = 0;
    const int cls_begin = has_obj ? 5 : 4;
    for (int j = cls_begin; j < c && j < cls_begin + nc; ++j) {
      if (row[j] > best_cls_score) {
        best_cls_score = row[j];
        best_cls = j - cls_begin;
      }
    }
    float score = has_obj ? row[4] * best_cls_score : best_cls_score;
    if (score < conf_thres_) {
      continue;
    }
    if (best_cls < 0 || best_cls >= kNumClasses) {
      continue;  // 类别表只覆盖 0~9
    }

    // letterbox 坐标 → 原图
    CoarseBox det;
    det.confidence = score;
    det.class_id = best_cls;
    const float x1 = (cx - bw / 2.f - pad_x) / scale;
    const float y1 = (cy - bh / 2.f - pad_y) / scale;
    const float x2 = (cx + bw / 2.f - pad_x) / scale;
    const float y2 = (cy + bh / 2.f - pad_y) / scale;
    det.box = cv::Rect2f(x1, y1, x2 - x1, y2 - y1);
    // 裁剪到图像内
    det.box = det.box & cv::Rect2f(0.f, 0.f, static_cast<float>(img_w), static_cast<float>(img_h));
    if (det.box.width < 1.f || det.box.height < 1.f) {
      continue;
    }
    candidates.push_back(det);
  }

  // NMS (IoU 阈值 nms_thres_)
  nmsFilter(candidates, static_cast<float>(nms_thres_));
  return candidates;
}

std::vector<CoarseBox> YoloDetector::detect(const cv::Mat & bgr)
{
  std::vector<CoarseBox> empty;
  if (!loaded_ || bgr.empty()) {
    return empty;
  }

  float scale = 1.f, pad_x = 0.f, pad_y = 0.f;
  const cv::Mat canvas = letterbox(bgr, scale, pad_x, pad_y);

  // BGR → RGB, 0~1 归一化, NCHW (swapRB=true)
  cv::Mat blob;
  cv::dnn::blobFromImage(canvas, blob, 1.0 / 255.0, cv::Size(kInputSize, kInputSize),
                         cv::Scalar(), true, false, CV_32F);
  net_.setInput(blob);
  cv::Mat output;
  try {
    net_.forward(output);
  } catch (const cv::Exception & e) {
    std::fprintf(stderr, "[YoloDetector] forward 失败: %s\n", e.what());
    return empty;
  }
  return parseOutput(output, scale, pad_x, pad_y, bgr.cols, bgr.rows);
}

}  // namespace armor_detector
