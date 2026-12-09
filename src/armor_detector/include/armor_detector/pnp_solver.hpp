// armor_detector/pnp_solver.hpp
// 装甲板 PnP 解算: 3D 模型点按 2027 规则尺寸 (灯条发光中心为基准, 见 architecture.md §3),
// 图像点为精修四角点 (TL,TR,BR,BL), 使用 cv::solvePnP(SOLVEPNP_IPPE)
#pragma once

#include <geometry_msgs/msg/quaternion.hpp>
#include <opencv2/core.hpp>

#include <vector>

namespace armor_detector
{

class PnPSolver
{
public:
  // camera_matrix: 3x3 CV_64F; dist_coeffs: 畸变系数 (可为空)
  PnPSolver(const cv::Mat & camera_matrix, const cv::Mat & dist_coeffs);

  // 四角点顺序必须为 TL,TR,BR,BL; type: 0=小装甲 1=大装甲
  // 成功返回 true, rvec/tvec 为 CV_64F 3x1 (tvec 单位 m, camera_optical_frame)
  bool solve(const std::vector<cv::Point2f> & corners, int type,
             cv::Mat & rvec, cv::Mat & tvec) const;

  // 图像点到图像中心 (cx,cy) 的像素距离
  double distanceToImageCenter(const cv::Point2f & point) const;

  // 旋转向量 → 四元数 (无需 tf2, 手动 Rodrigues + Shepperd 公式)
  static geometry_msgs::msg::Quaternion rvecToQuaternion(const cv::Mat & rvec);

private:
  // 3D 模型点 (m), 中心为原点, 顺序与图像四角点一致 TL,TR,BR,BL
  // 小装甲 135mm x 55mm → (±0.0675, ±0.0275)
  // 大装甲 225mm x 55mm → (±0.1125, ±0.0275)
  std::vector<cv::Point3f> small_points_;
  std::vector<cv::Point3f> large_points_;

  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;
};

}  // namespace armor_detector
