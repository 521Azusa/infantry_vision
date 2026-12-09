// armor_detector/detector.cpp
// 装甲板检测器主流程:
//   融合路径 (use_yolo=true):  YOLO 粗定位 → 左右灯条 ROI 精修四角点 → PnP
//   传统路径 (use_yolo=false): 二值化 → 形态学 → 灯条 → 两两配对 → 数字分类 → PnP
// 两条路径最后统一做敌方颜色过滤, 输出一帧全部检测结果
#include "armor_detector/detector.hpp"

#include "armor_detector/light_refiner.hpp"
#include "armor_detector/number_classifier.hpp"
#include "armor_detector/pnp_solver.hpp"
#include "armor_detector/yolo_detector.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

namespace armor_detector
{

Detector::Detector(const Options & opt)
: options_(opt)
{
  // 灯条提取/精修 (两条路径共用几何筛选参数与二值化阈值)
  light_refiner_ = std::make_unique<LightRefiner>(opt.light, opt.binary_thres);

  // YOLO 粗定位: 模型文件不存在/加载失败时打 WARN 语义的提示并自动回退传统路径
  if (opt.use_yolo) {
    yolo_ = std::make_unique<YoloDetector>();
    if (yolo_->load(opt.model_path, opt.conf_thres, opt.nms_thres)) {
      use_fusion_ = true;
    } else {
      std::fprintf(
        stderr, "[armor_detector] WARN: YOLO 模型不可用 (model_path=\"%s\"), 自动回退传统灯条路径\n",
        opt.model_path.c_str());
      yolo_.reset();
      use_fusion_ = false;
    }
  }

  // 数字分类器 (传统路径可选): 不存在则 number 恒为 0 并继续
  if (!opt.classifier_model_path.empty()) {
    classifier_ = std::make_unique<NumberClassifier>(
      opt.classifier_model_path, opt.classifier_thres);
    if (!classifier_->loaded()) {
      std::fprintf(
        stderr, "[armor_detector] WARN: 数字分类器不可用 (classifier_model_path=\"%s\"), number 将恒为 0\n",
        opt.classifier_model_path.c_str());
    }
  }
}

Detector::~Detector() = default;

void Detector::setCameraInfo(const cv::Mat & camera_matrix, const cv::Mat & dist_coeffs)
{
  pnp_solver_ = std::make_unique<PnPSolver>(camera_matrix, dist_coeffs);
}

std::vector<Armor> Detector::detect(const cv::Mat & bgr, cv::Mat * debug_image)
{
  std::vector<Armor> armors;
  if (bgr.empty()) {
    return armors;
  }

  // 调试图初始化为原图 (路径绘制中间量, finalize 绘制最终结果)
  if (debug_image != nullptr) {
    *debug_image = bgr.clone();
  }

  if (use_fusion_) {
    try {
      armors = detectFusion(bgr, debug_image);
    } catch (const cv::Exception & e) {
      // 单帧推理异常不致节点退出, 该帧回退传统路径
      std::fprintf(stderr, "[armor_detector] WARN: YOLO 推理异常, 本帧回退传统路径: %s\n", e.what());
      armors = detectTraditional(bgr, debug_image);
    }
  } else {
    armors = detectTraditional(bgr, debug_image);
  }

  finalize(armors, debug_image);
  return armors;
}

std::vector<Armor> Detector::detectFusion(const cv::Mat & bgr, cv::Mat * debug_image)
{
  std::vector<Armor> armors;
  const std::vector<CoarseBox> boxes = yolo_->detect(bgr);

  for (const auto & cb : boxes) {
    // 裁剪/取整到像素框 (ROI 与角点需要整数 Rect)
    cv::Rect box(
      static_cast<int>(std::lround(cb.box.x)), static_cast<int>(std::lround(cb.box.y)),
      static_cast<int>(std::lround(cb.box.width)), static_cast<int>(std::lround(cb.box.height)));
    box &= cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (box.width < 4 || box.height < 4) {
      continue;
    }

    Armor armor;
    // type 由框宽高比判断: >2.5 为大装甲 (小 135/55≈2.45, 大 225/55≈4.09)
    const double aspect = static_cast<double>(box.width) / static_cast<double>(box.height);
    armor.type = (aspect > 2.5) ? 1 : 0;
    // 类别 0-4=蓝方, 5-9=红方 (见 README 类别表)
    armor.color = yoloClassToColor(cb.class_id);
    armor.number = yoloClassToNumber(cb.class_id);
    armor.confidence = cb.confidence;
    armor.center = cv::Point2f(
      box.x + box.width * 0.5f, box.y + box.height * 0.5f);

    // 灯条 ROI 精修: 找到两灯条 → 亚像素四角点; 否则 light_loss=true 用框四角
    std::vector<cv::Point2f> corners;
    const bool refined = light_refiner_->refine(bgr, box, corners);
    armor.corners = std::move(corners);
    armor.light_loss = !refined;

    armors.push_back(std::move(armor));
  }

  // 调试图: 画 YOLO 粗框 (黄色)
  if (debug_image != nullptr && !debug_image->empty()) {
    for (const auto & cb : boxes) {
      const cv::Rect box(
        static_cast<int>(std::lround(cb.box.x)), static_cast<int>(std::lround(cb.box.y)),
        static_cast<int>(std::lround(cb.box.width)), static_cast<int>(std::lround(cb.box.height)));
      cv::rectangle(*debug_image, box, cv::Scalar(0, 255, 255), 1);
      char buf[64];
      std::snprintf(
        buf, sizeof(buf), "yolo c=%.2f cls=%d", cb.confidence, cb.class_id);
      cv::putText(
        *debug_image, buf, cv::Point(box.x, std::max(12, box.y - 4)),
        cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 255), 1);
    }
  }
  return armors;
}

std::vector<Armor> Detector::detectTraditional(const cv::Mat & bgr, cv::Mat * debug_image)
{
  // 1) 灰度 → 固定阈值二值化 (binary_thres)
  cv::Mat gray;
  if (bgr.channels() == 1) {
    gray = bgr;
  } else {
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  }
  cv::Mat binary;
  cv::threshold(gray, binary, options_.binary_thres, 255, cv::THRESH_BINARY);

  // 2) 形态学闭运算 (补灯条内部小孔)。
  //    不能用开运算: 远距离灯条仅 2~4px 宽, 3x3 open 会把整条灯条抹掉;
  //    去孤立噪点交给 findLights 的面积下限 (kMinLightArea) 即可。
  const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2, 2));
  cv::morphologyEx(binary, binary, cv::MORPH_CLOSE, kernel);

  // 3) 灯条提取 (几何筛选 + 轮廓内 R 和 vs B 和 判颜色)
  const std::vector<Light> lights = light_refiner_->findLights(bgr, binary);

  // 4) 两两配对 (长度比 / 中心距归一化 / 连线倾角 / 同色)
  std::vector<Armor> armors = matchLights(lights);

  // 5) 可选数字分类 (模型不可用则 number=0 并继续)
  if (classifier_ != nullptr && classifier_->loaded()) {
    for (auto & armor : armors) {
      armor.number = classifier_->classify(bgr, armor);
    }
  }

  // 调试图: 左下角叠加二值图缩略图, 方便观察 binary_thres 是否合适
  if (debug_image != nullptr && !debug_image->empty()) {
    cv::Mat bin_small;
    cv::resize(binary, bin_small, cv::Size(), 0.25, 0.25);
    cv::Mat bin_bgr;
    cv::cvtColor(bin_small, bin_bgr, cv::COLOR_GRAY2BGR);
    const int w = bin_bgr.cols, h = bin_bgr.rows;
    if (w < debug_image->cols && h < debug_image->rows) {
      bin_bgr.copyTo((*debug_image)(cv::Rect(0, debug_image->rows - h, w, h)));
    }
  }
  return armors;
}

std::vector<Armor> Detector::matchLights(const std::vector<Light> & lights) const
{
  std::vector<Armor> armors;
  const auto & p = options_.armor;

  for (size_t i = 0; i < lights.size(); ++i) {
    for (size_t j = i + 1; j < lights.size(); ++j) {
      const Light & l1 = lights[i];
      const Light & l2 = lights[j];

      // 两灯条需同色; COLOR_UNKNOWN (过曝白核) 可与任意颜色配对
      // (敌方颜色过滤统一在 finalize)
      if (l1.color != COLOR_UNKNOWN && l2.color != COLOR_UNKNOWN &&
        l1.color != l2.color)
      {
        continue;
      }

      // 长度比: 短/长 >= min_light_ratio
      const double len_min = std::min(l1.length, l2.length);
      const double len_max = std::max(l1.length, l2.length);
      if (len_max < 1e-6) {
        continue;
      }
      const double light_ratio = len_min / len_max;
      if (light_ratio < p.min_light_ratio) {
        continue;
      }

      // 中心距 (用两灯条平均长度归一化): 小装甲 [min, mid), 大装甲 [mid, max]
      const double avg_length = (l1.length + l2.length) * 0.5;
      const double center_dist = cv::norm(l1.center - l2.center) / avg_length;
      if (center_dist < p.center_dist_min || center_dist > p.center_dist_max) {
        continue;
      }

      // 连线倾角 (相对水平方向) < max_angle
      const cv::Point2f diff = l1.center - l2.center;
      const double angle = std::atan2(std::abs(diff.y), std::abs(diff.x)) * 180.0 / CV_PI;
      if (angle >= p.max_angle) {
        continue;
      }

      // 平行性: 同板两灯条方向近似平行 (带符号方向点积).
      // 主灯条与侧装甲灯条的跨板误配对方向夹角大, 此检查是主要防线
      const cv::Point2f axis1 = l1.top - l1.bottom;
      const cv::Point2f axis2 = l2.top - l2.bottom;
      const double n1 = cv::norm(axis1), n2 = cv::norm(axis2);
      if (n1 < 1e-6 || n2 < 1e-6) {
        continue;
      }
      const double cos_dir = axis1.dot(axis2) / (n1 * n2);
      if (cos_dir < std::cos(p.max_tilt_diff * CV_PI / 180.0)) {
        continue;
      }

      // 矩形一致性: 两灯条的上端距 ≈ 下端距 (透视下允许 max_rect_diff 差异)
      const double d_top = cv::norm(l1.top - l2.top);
      const double d_bot = cv::norm(l1.bottom - l2.bottom);
      const double d_max = std::max(d_top, d_bot);
      if (d_max < 1e-6 || std::abs(d_top - d_bot) / d_max > p.max_rect_diff) {
        continue;
      }

      // 通过筛选: 组装装甲板
      Armor armor;
      if (l1.center.x <= l2.center.x) {
        armor.left_light = l1;
        armor.right_light = l2;
      } else {
        armor.left_light = l2;
        armor.right_light = l1;
      }
      armor.center = (armor.left_light.center + armor.right_light.center) * 0.5f;
      armor.type = (center_dist >= p.center_dist_mid) ? 1 : 0;
      // 左灯条过曝 UNKNOWN 时退用右灯条的颜色
      armor.color = (armor.left_light.color != COLOR_UNKNOWN) ?
        armor.left_light.color : armor.right_light.color;
      armor.number = 0;       // 数字分类阶段填充 (无分类器时保持 0)
      armor.confidence = 1.f; // 传统路径无检测置信度概念
      armor.light_loss = false;
      // 四角点: 左右灯条端点 → TL,TR,BR,BL
      armor.corners = {
        armor.left_light.top, armor.right_light.top,
        armor.right_light.bottom, armor.left_light.bottom};
      armors.push_back(std::move(armor));
    }
  }
  return armors;
}

void Detector::finalize(std::vector<Armor> & armors, cv::Mat * debug_image)
{
  // 1) 敌方颜色过滤: 只保留敌方装甲
  //    编码相反: GimbalState.detect_color 0=红 1=蓝 (敌方颜色),
  //              Armor.color             0=蓝 1=红
  //    敌红(detect=0) 时保留 color=1, 敌蓝(detect=1) 时保留 color=0
  //    => 保留条件 a.color != detect_color, 即 erase a.color == detect_color
  //    COLOR_UNKNOWN (过曝白核) 无法判敌我, 保留交给跟踪/目标选择
  const int target_color = detect_color_.load();
  armors.erase(
    std::remove_if(
      armors.begin(), armors.end(),
      [target_color](const Armor & a) {
        return a.color != COLOR_UNKNOWN && a.color == target_color;
      }),
    armors.end());

  // 2) PnP 解算 (精修四点 / YOLO 框四角 / 传统灯条端点均适用)
  if (pnp_solver_ != nullptr) {
    for (auto & armor : armors) {
      armor.distance_to_center = pnp_solver_->distanceToImageCenter(armor.center);
      if (armor.corners.size() == 4 &&
        pnp_solver_->solve(armor.corners, armor.type, armor.rvec, armor.tvec))
      {
        armor.pose_valid = true;
      } else {
        armor.pose_valid = false;
      }
    }
  }

  // 3) 调试图: 灯条端点/连线 + 装甲板四角 + 文本信息
  if (debug_image == nullptr || debug_image->empty()) {
    return;
  }
  for (const auto & armor : armors) {
    const cv::Scalar color_scalar =
      (armor.color == COLOR_RED) ? cv::Scalar(0, 0, 255) : cv::Scalar(255, 0, 0);

    // 灯条 (传统路径有灯条信息, 融合路径精修成功时也回填在 corners 里)
    if (armor.left_light.length > 0.0) {
      cv::line(
        *debug_image, armor.left_light.top, armor.left_light.bottom, color_scalar, 2);
      cv::line(
        *debug_image, armor.right_light.top, armor.right_light.bottom, color_scalar, 2);
      cv::circle(*debug_image, armor.left_light.top, 3, cv::Scalar(255, 255, 255), -1);
      cv::circle(*debug_image, armor.left_light.bottom, 3, cv::Scalar(255, 255, 255), -1);
      cv::circle(*debug_image, armor.right_light.top, 3, cv::Scalar(255, 255, 255), -1);
      cv::circle(*debug_image, armor.right_light.bottom, 3, cv::Scalar(255, 255, 255), -1);
    }

    // 四角连线: 精修成功绿色, light_loss 橙色
    const cv::Scalar quad_color = armor.light_loss ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 255, 0);
    if (armor.corners.size() == 4) {
      for (int k = 0; k < 4; ++k) {
        cv::line(*debug_image, armor.corners[k], armor.corners[(k + 1) % 4], quad_color, 2);
      }
    }
    cv::circle(*debug_image, armor.center, 3, cv::Scalar(0, 255, 255), -1);

    // 文本: number / type / conf / light_loss
    char buf[96];
    std::snprintf(
      buf, sizeof(buf), "%u %s c=%.2f%s", static_cast<unsigned>(armor.number),
      armor.type == 1 ? "LARGE" : "small", armor.confidence,
      armor.light_loss ? " LOSS" : "");
    const cv::Point2f text_pos =
      (armor.corners.size() == 4) ? armor.corners[0] : armor.center;
    cv::putText(
      *debug_image, buf, cv::Point(static_cast<int>(text_pos.x),
      std::max(15, static_cast<int>(text_pos.y) - 6)),
      cv::FONT_HERSHEY_SIMPLEX, 0.6, quad_color, 2);
  }
}

}  // namespace armor_detector
