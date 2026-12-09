// armor_detector/pnp_solver.cpp
// 装甲板 PnP 解算实现 (cv::solvePnP + SOLVEPNP_IPPE)
#include "armor_detector/pnp_solver.hpp"

#include <opencv2/calib3d.hpp>

#include <cmath>

namespace armor_detector
{

namespace
{
// 装甲板半宽/半高 (m), 灯条发光中心基准
constexpr double kSmallHalfW = 0.0675;   // 小装甲 135mm / 2
constexpr double kLargeHalfW = 0.1125;   // 大装甲 225mm / 2
constexpr double kHalfH = 0.0275;        // 高度 55mm / 2 (大小装甲相同)

// 构造与图像四角点 (TL,TR,BR,BL) 对应的 3D 模型点
// 相机光学系: x 右 y 下 z 前, 装甲板平面 z=0, 中心为原点
std::vector<cv::Point3f> makeArmorPoints(double half_w)
{
  std::vector<cv::Point3f> pts;
  pts.emplace_back(static_cast<float>(-half_w), static_cast<float>(kHalfH), 0.f);   // TL
  pts.emplace_back(static_cast<float>(half_w), static_cast<float>(kHalfH), 0.f);    // TR
  pts.emplace_back(static_cast<float>(half_w), static_cast<float>(-kHalfH), 0.f);   // BR
  pts.emplace_back(static_cast<float>(-half_w), static_cast<float>(-kHalfH), 0.f);  // BL
  return pts;
}
}  // namespace

PnPSolver::PnPSolver(const cv::Mat & camera_matrix, const cv::Mat & dist_coeffs)
{
  camera_matrix_ = camera_matrix.clone();
  if (camera_matrix_.type() != CV_64F) {
    camera_matrix_.convertTo(camera_matrix_, CV_64F);
  }
  if (dist_coeffs.empty()) {
    dist_coeffs_ = cv::Mat::zeros(1, 5, CV_64F);
  } else {
    dist_coeffs_ = dist_coeffs.clone();
    if (dist_coeffs_.type() != CV_64F) {
      dist_coeffs_.convertTo(dist_coeffs_, CV_64F);
    }
  }
  small_points_ = makeArmorPoints(kSmallHalfW);
  large_points_ = makeArmorPoints(kLargeHalfW);
}

bool PnPSolver::solve(const std::vector<cv::Point2f> & corners, int type,
                      cv::Mat & rvec, cv::Mat & tvec) const
{
  if (corners.size() != 4 || camera_matrix_.empty()) {
    return false;
  }
  const std::vector<cv::Point3f> & object_points =
    (type == 1) ? large_points_ : small_points_;
  return cv::solvePnP(
    object_points, corners, camera_matrix_, dist_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);
}

double PnPSolver::distanceToImageCenter(const cv::Point2f & point) const
{
  const double cx = camera_matrix_.at<double>(0, 2);
  const double cy = camera_matrix_.at<double>(1, 2);
  return std::hypot(point.x - cx, point.y - cy);
}

geometry_msgs::msg::Quaternion PnPSolver::rvecToQuaternion(const cv::Mat & rvec)
{
  geometry_msgs::msg::Quaternion q;
  // Rodrigues → 旋转矩阵
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  if (R.type() != CV_64F) {
    R.convertTo(R, CV_64F);
  }
  const double m00 = R.at<double>(0, 0), m01 = R.at<double>(0, 1), m02 = R.at<double>(0, 2);
  const double m10 = R.at<double>(1, 0), m11 = R.at<double>(1, 1), m12 = R.at<double>(1, 2);
  const double m20 = R.at<double>(2, 0), m21 = R.at<double>(2, 1), m22 = R.at<double>(2, 2);

  // Shepperd 方法: 按迹选择最大分量, 数值稳定
  const double trace = m00 + m11 + m22;
  double x, y, z, w;
  if (trace > 0.0) {
    const double s = std::sqrt(trace + 1.0) * 2.0;  // s = 4*w
    w = 0.25 * s;
    x = (m21 - m12) / s;
    y = (m02 - m20) / s;
    z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;  // s = 4*x
    w = (m21 - m12) / s;
    x = 0.25 * s;
    y = (m01 + m10) / s;
    z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;  // s = 4*y
    w = (m02 - m20) / s;
    x = (m01 + m10) / s;
    y = 0.25 * s;
    z = (m12 + m21) / s;
  } else {
    const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;  // s = 4*z
    w = (m10 - m01) / s;
    x = (m02 + m20) / s;
    y = (m12 + m21) / s;
    z = 0.25 * s;
  }
  // 归一化
  const double norm = std::sqrt(x * x + y * y + z * z + w * w);
  if (norm > 1e-12) {
    x /= norm;
    y /= norm;
    z /= norm;
    w /= norm;
  }
  q.x = x;
  q.y = y;
  q.z = z;
  q.w = w;
  return q;
}

}  // namespace armor_detector
