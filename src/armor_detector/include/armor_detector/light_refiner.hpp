// armor_detector/light_refiner.hpp
// 灯条提取与精修:
//   1) 传统路径: 全图二值图 → findContours → 几何筛选 + 颜色 (R 和 vs B 和) 判定
//   2) 融合路径: 对 YOLO 粗框左右两侧取灯条 ROI (框宽 x 0.35), 在 ROI 内
//      二值化 + findContours 找灯条, 取离框中心最近的有效灯条,
//      两灯条端点经亚像素修正得到四角点 (TL,TR,BR,BL)
#pragma once

#include <opencv2/core.hpp>

#include <vector>

#include "armor_detector/detector.hpp"  // LightParams / Light (共享类型)

namespace armor_detector
{

class LightRefiner
{
public:
  LightRefiner(const LightParams & params, int binary_thres);

  void setParams(const LightParams & params) {params_ = params;}
  void setBinaryThres(int thres) {binary_thres_ = thres;}

  // 几何筛选: 短边/长边 ∈ [min_ratio, max_ratio], 相对竖直倾角 < max_angle, 面积合理
  bool isLight(const Light & light) const;

  // 传统路径: 从二值图提取全部通过几何筛选的灯条; bgr 用于轮廓内颜色判定
  std::vector<Light> findLights(const cv::Mat & bgr, const cv::Mat & binary) const;

  // 融合路径: 精修 YOLO 粗框四角点
  //  - 两侧都找到有效灯条: 用灯条端点 (亚像素) 组成 TL,TR,BR,BL, 返回 true
  //  - 任一侧缺失: corners 填 YOLO 框四角, 返回 false (light_loss=true)
  bool refine(const cv::Mat & bgr, const cv::Rect & box,
              std::vector<cv::Point2f> & corners) const;

private:
  // 由轮廓 minAreaRect 构造 Light (端点/长度/宽度/倾角)
  static Light makeLight(const cv::RotatedRect & rect, double area);

  // 在单个 ROI 内: 灰度 → 二值化 → 3x3 开运算 → findContours → 几何筛选
  // 返回有效灯条 (相对全图坐标)
  std::vector<Light> findLightsInRoi(const cv::Mat & bgr, const cv::Rect & roi) const;

  // 取离参考点 (粗框中心) 最近的灯条; 无有效灯条返回 nullptr
  static const Light * nearestLight(
    const std::vector<Light> & lights, const cv::Point2f & ref);

  // 四角点按 TL,TR,BR,BL 排序 (TL=min(x+y), BR=max(x+y), TR=max(x-y), BL=min(x-y))
  static void sortCorners(std::vector<cv::Point2f> & corners);

  // 端点亚像素修正 (cornerSubPix, 窗口 5x5)
  static void refinePoint(const cv::Mat & gray, cv::Point2f & pt);

  LightParams params_;
  int binary_thres_{80};
};

}  // namespace armor_detector
