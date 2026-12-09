// 海康 MV-CS016-10UC 工业相机封装
// 基于海康 MVS SDK（MvCameraControl.h）：枚举 -> 打开 -> 配置 -> 取流 -> BayerRG8 转 BGR8
#ifndef MV_CAMERA__HIK_CAMERA_HPP_
#define MV_CAMERA__HIK_CAMERA_HPP_

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

#include "MvCameraControl.h"

namespace mv_camera
{

class HikCamera
{
public:
  explicit HikCamera(rclcpp::Logger logger);
  ~HikCamera();

  // 禁止拷贝（持有相机句柄）
  HikCamera(const HikCamera &) = delete;
  HikCamera & operator=(const HikCamera &) = delete;

  /// 枚举 GigE/USB3 设备并打开相机。
  /// device_sn 为空时取第一台；非空时按序列号匹配，匹配不到返回 false。
  bool open(const std::string & device_sn);

  /// 关闭设备并释放句柄（可重复调用）
  void close();

  /// 配置分辨率 / 曝光 / 增益 / 帧率 / 像素格式，必须在 startGrabbing() 之前调用。
  /// 分辨率以相机实际生效值为准（回读到 width()/height()）。
  bool configure(
    int width, int height,
    double exposure_time_us, double gain_db,
    double frame_rate_hz, const std::string & pixel_format);

  /// 开始取流 / 停止取流
  bool startGrabbing();
  void stopGrabbing();

  /// 取一帧并转换为 BGR8。
  /// bgr 会被创建为 (height x width, CV_8UC3) 并由调用方持有，转换失败返回 false。
  /// 内部使用 MV_CC_GetImageBuffer + MV_CC_ConvertPixelTypeEx。
  bool grabBgr(cv::Mat & bgr, unsigned int timeout_ms);

  /// 运行时动态设置曝光 / 增益（线程安全，内部加锁）
  bool setExposureTime(double exposure_time_us);
  bool setGain(double gain_db);

  double exposureTime();
  double gain();

  bool isOpened() const {return handle_ != nullptr;}
  bool isGrabbing() const {return grabbing_;}
  int width() const {return width_;}
  int height() const {return height_;}
  const std::string & deviceSn() const {return device_sn_;}

private:
  // ---- 以下两个为不加锁版本，调用方必须持有 mutex_ ----
  bool applyExposureTime(double exposure_time_us);
  bool applyGain(double gain_db);

  // 设置枚举节点；required=true 时失败记 ERROR，否则记 WARN
  bool setEnumValue(const char * key, const char * symbol, bool required);
  // 回读并打印当前相机参数
  void logCurrentParams();

  // 工具：从设备信息里取序列号
  static std::string deviceSerial(const MV_CC_DEVICE_INFO * info);
  // 工具：bayer_rg8 -> BayerRG8（未知格式返回空串）
  static std::string toGenIcamPixelFormat(const std::string & pixel_format);

  rclcpp::Logger logger_;

  void * handle_{nullptr};          // MVS SDK 设备句柄
  bool sdk_initialized_{false};     // 是否已调用 MV_CC_Initialize
  std::atomic<bool> grabbing_{false};

  // 保护 SDK 参数读写（取流线程 与 on_set_parameters 回调 可能并发）
  // 注意：grabBgr() 刻意不持此锁，避免参数设置被最长 timeout 卡住
  mutable std::mutex mutex_;

  int width_{0};
  int height_{0};
  std::string device_sn_;
};

}  // namespace mv_camera

#endif  // MV_CAMERA__HIK_CAMERA_HPP_
