// armor_detector/light_refiner.cpp
// 灯条提取与精修实现
#include "armor_detector/light_refiner.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace armor_detector
{

namespace
{
// 灯条面积绝对阈值 (像素^2): 过小为噪点, 过大为反光/误检
// 远距离灯条只有 2~4px 宽、面积可小到 10 左右, 下限不能设高 (12 会漏检)
constexpr double kMinLightArea = 6.0;
constexpr double kMaxLightArea = 50000.0;

// 颜色判别的平局容差: |R-B|/(R+B) 小于此值视为过曝白核 → COLOR_UNKNOWN
// 灯条中心饱和成白色时 R≈B, 强行判色等于抛硬币 (实测蓝灯条会被判红)
constexpr double kColorTieTol = 0.06;

// 融合路径 ROI 相对粗框的垂直扩展比例 (灯条可能略超出框高)
constexpr float kRoiHeightExpand = 0.1f;

// 灯条端点亚像素修正窗口
constexpr int kSubpixWindow = 5;
}  // namespace

LightRefiner::LightRefiner(const LightParams & params, int binary_thres)
: params_(params), binary_thres_(binary_thres)
{
}

Light LightRefiner::makeLight(const cv::RotatedRect & rect, double area)
{
  Light light;
  light.rect = rect;
  light.area = area;

  // minAreaRect 四角按 y 排序: 上两点均值为 top, 下两点均值为 bottom
  cv::Point2f pts[4];
  rect.points(pts);
  std::sort(pts, pts + 4, [](const cv::Point2f & a, const cv::Point2f & b) {return a.y < b.y;});
  light.top = (pts[0] + pts[1]) * 0.5f;
  light.bottom = (pts[2] + pts[3]) * 0.5f;
  light.center = rect.center;
  light.length = cv::norm(light.top - light.bottom);
  light.width = cv::norm(pts[0] - pts[1]);  // 上边近似短边
  // 相对竖直方向倾角 (度): dx 为水平偏移, dy 为竖直高度
  light.tilt_angle =
    std::atan2(std::abs(light.top.x - light.bottom.x),
               std::abs(light.top.y - light.bottom.y)) * 180.0 / CV_PI;
  return light;
}

bool LightRefiner::isLight(const Light & light) const
{
  if (light.length < 1e-3) {
    return false;
  }
  const double ratio = light.width / light.length;  // 短边/长边
  const bool ratio_ok = ratio >= params_.min_ratio && ratio <= params_.max_ratio;
  const bool angle_ok = light.tilt_angle < params_.max_angle;
  const bool area_ok = light.area >= kMinLightArea && light.area <= kMaxLightArea;
  return ratio_ok && angle_ok && area_ok;
}

std::vector<Light> LightRefiner::findLights(const cv::Mat & bgr, const cv::Mat & binary) const
{
  std::vector<Light> lights;
  if (binary.empty()) {
    return lights;
  }
  // findContours 要求可写输入
  cv::Mat bin = binary.clone();
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(bin, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  for (const auto & contour : contours) {
    // 注意: 1~2px 宽的细灯条经 CHAIN_APPROX_SIMPLE 简化后只剩 ~4 个角点,
    // 不能用 <5 过滤 (会把细灯条整条丢掉); minAreaRect 最少 3 点,
    // 噪点由后面的面积下限 kMinLightArea 兜底
    if (contour.size() < 3) {
      continue;
    }
    const double area = cv::contourArea(contour);
    const cv::RotatedRect rect = cv::minAreaRect(contour);
    Light light = makeLight(rect, area);
    if (!isLight(light)) {
      continue;
    }

    // 颜色判定: 轮廓内红色通道和 vs 蓝色通道和 (BGR: [2]=R, [0]=B)
    const cv::Rect bound = rect.boundingRect() & cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (bound.area() <= 0 || bgr.channels() != 3) {
      continue;
    }
    double sum_r = 0.0, sum_b = 0.0;
    for (int y = bound.y; y < bound.y + bound.height; ++y) {
      const cv::Vec3b * row = bgr.ptr<cv::Vec3b>(y);
      for (int x = bound.x; x < bound.x + bound.width; ++x) {
        if (cv::pointPolygonTest(contour, cv::Point2f(static_cast<float>(x), static_cast<float>(y)), false) >= 0) {
          sum_b += row[x][0];
          sum_r += row[x][2];
        }
      }
    }
    // 颜色判定: 过曝白核 (|R-B| 占比过小) 标记 UNKNOWN, 不做敌我过滤
    const double total = sum_r + sum_b;
    const double tie = std::abs(sum_r - sum_b) / std::max(total, 1.0);
    if (tie < kColorTieTol) {
      light.color = COLOR_UNKNOWN;
    } else {
      light.color = (sum_r > sum_b) ? COLOR_RED : COLOR_BLUE;
    }
    lights.push_back(light);
  }
  return lights;
}

const Light * LightRefiner::nearestLight(const std::vector<Light> & lights,
                                         const cv::Point2f & ref)
{
  const Light * best = nullptr;
  double best_dist = 1e18;
  for (const auto & light : lights) {
    const double d = cv::norm(light.center - ref);
    if (d < best_dist) {
      best_dist = d;
      best = &light;
    }
  }
  return best;
}

void LightRefiner::sortCorners(std::vector<cv::Point2f> & corners)
{
  // TL=min(x+y), BR=max(x+y), TR=max(x-y), BL=min(x-y)
  auto sum = [](const cv::Point2f & p) {return p.x + p.y;};
  auto diff = [](const cv::Point2f & p) {return p.x - p.y;};
  cv::Point2f tl = corners[0], br = corners[0], tr = corners[0], bl = corners[0];
  for (const auto & p : corners) {
    if (sum(p) < sum(tl)) {tl = p;}
    if (sum(p) > sum(br)) {br = p;}
    if (diff(p) > diff(tr)) {tr = p;}
    if (diff(p) < diff(bl)) {bl = p;}
  }
  corners = {tl, tr, br, bl};
}

void LightRefiner::refinePoint(const cv::Mat & gray, cv::Point2f & pt)
{
  // 边界检查: 窗口需完全在图像内
  const int half = kSubpixWindow / 2 + 2;
  if (pt.x < half || pt.y < half || pt.x >= gray.cols - half || pt.y >= gray.rows - half) {
    return;
  }
  // cornerSubPix 入参要求容器 (vector<Point2f>)
  std::vector<cv::Point2f> pts{pt};
  cv::cornerSubPix(
    gray, pts, cv::Size(kSubpixWindow, kSubpixWindow), cv::Size(-1, -1),
    cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 10, 0.1));
  if (!pts.empty()) {
    pt = pts[0];
  }
}

std::vector<Light> LightRefiner::findLightsInRoi(const cv::Mat & bgr, const cv::Rect & roi) const
{
  std::vector<Light> lights;
  if (roi.width < 2 || roi.height < 2) {
    return lights;
  }
  const cv::Mat roi_img = bgr(roi);

  // 灰度 → 固定阈值二值化 → 3x3 开运算去噪
  cv::Mat gray;
  if (roi_img.channels() == 1) {
    gray = roi_img;
  } else {
    cv::cvtColor(roi_img, gray, cv::COLOR_BGR2GRAY);
  }
  cv::Mat binary;
  cv::threshold(gray, binary, binary_thres_, 255, cv::THRESH_BINARY);
  // 仅闭运算补孔; 不做开运算 —— 细灯条 (2~4px 宽) 会被 3x3 open 整条抹掉
  const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2, 2));
  cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel);

  // findContours (可写输入)
  cv::Mat bin = binary.clone();
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(bin, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  for (const auto & contour : contours) {
    // 同 findLights: 细灯条简化后角点少, 不能按 <5 过滤
    if (contour.size() < 3) {
      continue;
    }
    const double area = cv::contourArea(contour);
    cv::RotatedRect rect = cv::minAreaRect(contour);
    // ROI 局部坐标 → 全图坐标
    rect.center.x += static_cast<float>(roi.x);
    rect.center.y += static_cast<float>(roi.y);
    Light light = makeLight(rect, area);
    // makeLight 的端点由 rect 得到, 已随 center 平移
    if (isLight(light)) {
      lights.push_back(light);
    }
  }
  return lights;
}

bool LightRefiner::refine(const cv::Mat & bgr, const cv::Rect & box,
                          std::vector<cv::Point2f> & corners) const
{
  corners.clear();
  if (bgr.empty() || box.width < 4 || box.height < 4) {
    // 框太小无法精修, 直接用框四角
    corners = {
      cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y)),
      cv::Point2f(static_cast<float>(box.x + box.width), static_cast<float>(box.y)),
      cv::Point2f(static_cast<float>(box.x + box.width), static_cast<float>(box.y + box.height)),
      cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y + box.height))};
    return false;
  }

  // 左右两侧灯条 ROI: 框宽 x 0.35, 垂直方向上下各扩 10%
  const int roi_w = std::max(2, static_cast<int>(std::lround(box.width * 0.35)));
  const int expand = std::max(1, static_cast<int>(std::lround(box.height * kRoiHeightExpand)));
  const int top = std::max(0, box.y - expand);
  const int bottom = std::min(bgr.rows, box.y + box.height + expand);
  const int roi_h = bottom - top;
  if (roi_h < 4) {
    // 高度不足无法取 ROI: 回退 YOLO 框四角 (light_loss=true)
    corners = {
      cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y)),
      cv::Point2f(static_cast<float>(box.x + box.width), static_cast<float>(box.y)),
      cv::Point2f(static_cast<float>(box.x + box.width), static_cast<float>(box.y + box.height)),
      cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y + box.height))};
    return false;
  }

  cv::Rect left_roi(box.x, top, roi_w, roi_h);
  cv::Rect right_roi(box.x + box.width - roi_w, top, roi_w, roi_h);
  // 裁剪到图像内
  left_roi &= cv::Rect(0, 0, bgr.cols, bgr.rows);
  right_roi &= cv::Rect(0, 0, bgr.cols, bgr.rows);

  const cv::Point2f box_center(
    box.x + box.width * 0.5f, box.y + box.height * 0.5f);

  // 两侧各取离框中心最近的有效灯条
  const std::vector<Light> left_lights = findLightsInRoi(bgr, left_roi);
  const std::vector<Light> right_lights = findLightsInRoi(bgr, right_roi);
  const Light * left = nearestLight(left_lights, box_center);
  const Light * right = nearestLight(right_lights, box_center);

  if (left == nullptr || right == nullptr) {
    // 灯条缺失: 回退 YOLO 框四角 (light_loss=true)
    corners = {
      cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y)),
      cv::Point2f(static_cast<float>(box.x + box.width), static_cast<float>(box.y)),
      cv::Point2f(static_cast<float>(box.x + box.width), static_cast<float>(box.y + box.height)),
      cv::Point2f(static_cast<float>(box.x), static_cast<float>(box.y + box.height))};
    return false;
  }

  // 灯条端点亚像素修正 (灰度图上做 cornerSubPix)
  cv::Mat gray;
  if (bgr.channels() == 1) {
    gray = bgr;
  } else {
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  }
  cv::Point2f l_top = left->top, l_bottom = left->bottom;
  cv::Point2f r_top = right->top, r_bottom = right->bottom;
  refinePoint(gray, l_top);
  refinePoint(gray, l_bottom);
  refinePoint(gray, r_top);
  refinePoint(gray, r_bottom);

  // 两灯条端点 → 四角点, 排序为 TL,TR,BR,BL
  corners = {l_top, r_top, r_bottom, l_bottom};
  sortCorners(corners);
  return true;
}

}  // namespace armor_detector
