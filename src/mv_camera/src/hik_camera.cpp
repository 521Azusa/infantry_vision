// 海康 MVS SDK 封装实现
#include "hik_camera.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>

namespace mv_camera
{

namespace
{

// 转小写（用于 pixel_format 归一化）
std::string toLower(std::string s)
{
  std::transform(
    s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return s;
}

}  // namespace

HikCamera::HikCamera(rclcpp::Logger logger)
: logger_(logger.get_child("hik_camera"))
{
}

HikCamera::~HikCamera()
{
  close();
  if (sdk_initialized_) {
    MV_CC_Finalize();
    sdk_initialized_ = false;
  }
}

std::string HikCamera::deviceSerial(const MV_CC_DEVICE_INFO * info)
{
  if (info == nullptr) {
    return {};
  }
  const unsigned char * raw = nullptr;
  if (info->nTLayerType == MV_USB_DEVICE) {
    raw = info->SpecialInfo.stUsb3VInfo.chSerialNumber;
  } else if (info->nTLayerType == MV_GIGE_DEVICE) {
    raw = info->SpecialInfo.stGigEInfo.chSerialNumber;
  }
  if (raw == nullptr) {
    return {};
  }
  // 手动截断到缓冲区边界，避免读越界
  size_t len = 0;
  while (len < INFO_MAX_BUFFER_SIZE && raw[len] != 0u) {
    ++len;
  }
  return std::string(reinterpret_cast<const char *>(raw), len);
}

std::string HikCamera::toGenIcamPixelFormat(const std::string & pixel_format)
{
  const std::string key = toLower(pixel_format);
  if (key == "bayer_rg8") {return "BayerRG8";}
  if (key == "bayer_gb8") {return "BayerGB8";}
  if (key == "bayer_gr8") {return "BayerGR8";}
  if (key == "bayer_bg8") {return "BayerBG8";}
  if (key == "bayer_rg10") {return "BayerRG10";}
  if (key == "mono8") {return "Mono8";}
  return {};
}

bool HikCamera::open(const std::string & device_sn)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (handle_ != nullptr) {
    RCLCPP_ERROR(logger_, "相机已经打开，请先 close()");
    return false;
  }

  // 1) 初始化 SDK
  if (!sdk_initialized_) {
    const int ret = MV_CC_Initialize();
    if (ret != MV_OK) {
      RCLCPP_ERROR(logger_, "MV_CC_Initialize 失败, 错误码 0x%x", ret);
      return false;
    }
    sdk_initialized_ = true;
  }

  // 2) 枚举设备（GigE + USB3）
  MV_CC_DEVICE_INFO_LIST dev_list;
  std::memset(&dev_list, 0, sizeof(dev_list));
  int ret = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &dev_list);
  if (ret != MV_OK) {
    RCLCPP_ERROR(logger_, "MV_CC_EnumDevices 失败, 错误码 0x%x", ret);
    return false;
  }
  if (dev_list.nDeviceNum == 0) {
    RCLCPP_ERROR(logger_, "未发现任何相机，请检查 USB3.0 线缆、供电与 udev 权限");
    return false;
  }

  // 3) 挑选设备：device_sn 为空取第一台，否则按序列号匹配
  MV_CC_DEVICE_INFO * selected = nullptr;
  std::string selected_sn;
  for (unsigned int i = 0; i < dev_list.nDeviceNum; ++i) {
    MV_CC_DEVICE_INFO * info = dev_list.pDeviceInfo[i];
    if (info == nullptr) {
      continue;
    }
    const std::string sn = deviceSerial(info);
    RCLCPP_INFO(
      logger_, "发现相机[%u]: 序列号=%s, 传输层=0x%x",
      i, sn.empty() ? "(空)" : sn.c_str(), info->nTLayerType);

    if (device_sn.empty()) {
      if (selected == nullptr) {
        selected = info;
        selected_sn = sn;
      }
    } else if (sn == device_sn) {
      selected = info;
      selected_sn = sn;
      break;
    }
  }
  if (selected == nullptr) {
    if (device_sn.empty()) {
      RCLCPP_ERROR(logger_, "没有可用的相机设备");
    } else {
      RCLCPP_ERROR(logger_, "未找到序列号为 '%s' 的相机", device_sn.c_str());
    }
    return false;
  }

  // 4) 创建句柄并独占打开
  ret = MV_CC_CreateHandle(&handle_, selected);
  if (ret != MV_OK) {
    RCLCPP_ERROR(logger_, "MV_CC_CreateHandle 失败, 错误码 0x%x", ret);
    handle_ = nullptr;
    return false;
  }

  ret = MV_CC_OpenDevice(handle_, MV_ACCESS_Exclusive, 0);
  if (ret != MV_OK) {
    RCLCPP_ERROR(logger_, "MV_CC_OpenDevice 失败, 错误码 0x%x（可能被其他程序占用）", ret);
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    return false;
  }

  device_sn_ = selected_sn;
  RCLCPP_INFO(logger_, "相机已打开: 序列号=%s", device_sn_.empty() ? "(未知)" : device_sn_.c_str());
  return true;
}

void HikCamera::close()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (handle_ == nullptr) {
    return;
  }
  if (grabbing_) {
    MV_CC_StopGrabbing(handle_);
    grabbing_ = false;
  }
  MV_CC_CloseDevice(handle_);
  MV_CC_DestroyHandle(handle_);
  handle_ = nullptr;
  RCLCPP_INFO(logger_, "相机已关闭");
}

bool HikCamera::setEnumValue(const char * key, const char * symbol, bool required)
{
  // 调用方需持有 mutex_
  const int ret = MV_CC_SetEnumValueByString(handle_, key, symbol);
  if (ret != MV_OK) {
    if (required) {
      RCLCPP_ERROR(logger_, "设置 %s=%s 失败, 错误码 0x%x", key, symbol, ret);
    } else {
      RCLCPP_WARN(logger_, "设置 %s=%s 失败(错误码 0x%x)，已忽略", key, symbol, ret);
    }
    return false;
  }
  return true;
}

bool HikCamera::applyExposureTime(double exposure_time_us)
{
  // 调用方需持有 mutex_
  if (handle_ == nullptr) {
    RCLCPP_ERROR(logger_, "相机未打开，无法设置曝光");
    return false;
  }
  if (exposure_time_us <= 0.0) {
    RCLCPP_ERROR(logger_, "曝光时间必须 > 0，当前请求 %.1f µs", exposure_time_us);
    return false;
  }
  const int ret = MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(exposure_time_us));
  if (ret != MV_OK) {
    RCLCPP_ERROR(logger_, "设置 ExposureTime=%.1fµs 失败, 错误码 0x%x", exposure_time_us, ret);
    return false;
  }
  MVCC_FLOATVALUE cur = {};
  if (MV_CC_GetFloatValue(handle_, "ExposureTime", &cur) == MV_OK) {
    RCLCPP_INFO(
      logger_, "相机参数变化: exposure_time = %.1f µs (范围 %.1f ~ %.1f µs)",
      static_cast<double>(cur.fCurValue), static_cast<double>(cur.fMin),
      static_cast<double>(cur.fMax));
  } else {
    RCLCPP_INFO(logger_, "相机参数变化: exposure_time = %.1f µs", exposure_time_us);
  }
  return true;
}

bool HikCamera::applyGain(double gain_db)
{
  // 调用方需持有 mutex_
  if (handle_ == nullptr) {
    RCLCPP_ERROR(logger_, "相机未打开，无法设置增益");
    return false;
  }
  if (gain_db < 0.0) {
    RCLCPP_ERROR(logger_, "增益必须 >= 0，当前请求 %.2f dB", gain_db);
    return false;
  }
  const int ret = MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(gain_db));
  if (ret != MV_OK) {
    RCLCPP_ERROR(logger_, "设置 Gain=%.2fdB 失败, 错误码 0x%x", gain_db, ret);
    return false;
  }
  MVCC_FLOATVALUE cur = {};
  if (MV_CC_GetFloatValue(handle_, "Gain", &cur) == MV_OK) {
    RCLCPP_INFO(
      logger_, "相机参数变化: gain = %.2f dB (范围 %.2f ~ %.2f dB)",
      static_cast<double>(cur.fCurValue), static_cast<double>(cur.fMin),
      static_cast<double>(cur.fMax));
  } else {
    RCLCPP_INFO(logger_, "相机参数变化: gain = %.2f dB", gain_db);
  }
  return true;
}

void HikCamera::logCurrentParams()
{
  // 调用方需持有 mutex_
  MVCC_FLOATVALUE exposure = {};
  MVCC_FLOATVALUE gain = {};
  MVCC_FLOATVALUE fps = {};
  const float e = (MV_CC_GetFloatValue(handle_, "ExposureTime", &exposure) == MV_OK) ?
    exposure.fCurValue : -1.0f;
  const float g = (MV_CC_GetFloatValue(handle_, "Gain", &gain) == MV_OK) ? gain.fCurValue : -1.0f;
  const float f = (MV_CC_GetFloatValue(handle_, "AcquisitionFrameRate", &fps) == MV_OK) ?
    fps.fCurValue : -1.0f;

  RCLCPP_INFO(
    logger_, "相机参数汇总: 分辨率=%dx%d, 曝光=%.1fµs, 增益=%.2fdB, 帧率=%.2fHz",
    width_, height_, static_cast<double>(e), static_cast<double>(g), static_cast<double>(f));
}

bool HikCamera::configure(
  int width, int height,
  double exposure_time_us, double gain_db,
  double frame_rate_hz, const std::string & pixel_format)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (handle_ == nullptr) {
    RCLCPP_ERROR(logger_, "相机未打开，无法配置参数");
    return false;
  }

  // ---- 1) 像素格式（放在最前：改格式可能重置宽高） ----
  const std::string genicam_fmt = toGenIcamPixelFormat(pixel_format);
  if (genicam_fmt.empty()) {
    RCLCPP_ERROR(
      logger_, "不支持的 pixel_format: '%s'（支持: bayer_rg8/bayer_gb8/bayer_gr8/bayer_bg8/bayer_rg10/mono8）",
      pixel_format.c_str());
    return false;
  }
  if (!setEnumValue("PixelFormat", genicam_fmt.c_str(), true)) {
    return false;
  }

  // ---- 2) 关闭自动曝光 / 自动增益，否则手动值不生效 ----
  setEnumValue("ExposureAuto", "Off", false);
  setEnumValue("GainAuto", "Off", false);

  // ---- 3) 连续采集（关闭软触发） ----
  setEnumValue("TriggerMode", "Off", true);

  // ---- 4) 分辨率（先清偏移，再设宽高，最后回读实际值） ----
  const int rx = MV_CC_SetIntValueEx(handle_, "OffsetX", 0);
  const int ry = MV_CC_SetIntValueEx(handle_, "OffsetY", 0);
  if (rx != MV_OK || ry != MV_OK) {
    RCLCPP_WARN(logger_, "设置 OffsetX/OffsetY 失败(0x%x/0x%x)，忽略", rx, ry);
  }
  int ret = MV_CC_SetIntValueEx(handle_, "Width", width);
  if (ret != MV_OK) {
    RCLCPP_ERROR(logger_, "设置 Width=%d 失败, 错误码 0x%x", width, ret);
    return false;
  }
  ret = MV_CC_SetIntValueEx(handle_, "Height", height);
  if (ret != MV_OK) {
    RCLCPP_ERROR(logger_, "设置 Height=%d 失败, 错误码 0x%x", height, ret);
    return false;
  }

  MVCC_INTVALUE_EX w_val = {};
  MVCC_INTVALUE_EX h_val = {};
  if (MV_CC_GetIntValueEx(handle_, "Width", &w_val) == MV_OK) {
    width_ = static_cast<int>(w_val.nCurValue);
  } else {
    width_ = width;
  }
  if (MV_CC_GetIntValueEx(handle_, "Height", &h_val) == MV_OK) {
    height_ = static_cast<int>(h_val.nCurValue);
  } else {
    height_ = height;
  }
  if (width_ != width || height_ != height) {
    RCLCPP_WARN(
      logger_, "相机实际分辨率 %dx%d 与请求 %dx%d 不一致，以实际值为准",
      width_, height_, width, height);
  }

  // ---- 5) 帧率（部分固件需要先使能 AcquisitionFrameRateEnable） ----
  if (MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true) != MV_OK) {
    RCLCPP_WARN(logger_, "AcquisitionFrameRateEnable 设置失败，帧率可能不可控");
  }
  setEnumValue("AcquisitionFrameRateAuto", "Off", false);
  ret = MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", static_cast<float>(frame_rate_hz));
  if (ret != MV_OK) {
    RCLCPP_WARN(
      logger_, "设置 AcquisitionFrameRate=%.1fHz 失败(错误码 0x%x)，使用相机默认帧率",
      frame_rate_hz, ret);
  }

  // ---- 6) 曝光 / 增益 ----
  if (!applyExposureTime(exposure_time_us)) {
    return false;
  }
  if (!applyGain(gain_db)) {
    return false;
  }

  // ---- 7) 汇总打印 ----
  logCurrentParams();
  return true;
}

bool HikCamera::startGrabbing()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (handle_ == nullptr) {
    RCLCPP_ERROR(logger_, "相机未打开，无法开始取流");
    return false;
  }
  if (grabbing_) {
    return true;
  }
  // 预留 3 个缓存节点，避免上层偶发卡顿导致丢帧
  const int nret = MV_CC_SetImageNodeNum(handle_, 3);
  if (nret != MV_OK) {
    RCLCPP_WARN(logger_, "MV_CC_SetImageNodeNum(3) 失败(错误码 0x%x)，使用默认节点数", nret);
  }
  const int ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    RCLCPP_ERROR(logger_, "MV_CC_StartGrabbing 失败, 错误码 0x%x", ret);
    return false;
  }
  grabbing_ = true;
  RCLCPP_INFO(logger_, "取流已启动");
  return true;
}

void HikCamera::stopGrabbing()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (handle_ == nullptr || !grabbing_) {
    return;
  }
  const int ret = MV_CC_StopGrabbing(handle_);
  if (ret != MV_OK) {
    RCLCPP_WARN(logger_, "MV_CC_StopGrabbing 失败, 错误码 0x%x", ret);
  }
  grabbing_ = false;
  RCLCPP_INFO(logger_, "取流已停止");
}

bool HikCamera::grabBgr(cv::Mat & bgr, unsigned int timeout_ms)
{
  // 刻意不加 mutex_：取流与参数设置可并发，且不能被参数回调阻塞
  if (handle_ == nullptr || !grabbing_) {
    return false;
  }

  MV_FRAME_OUT frame;
  std::memset(&frame, 0, sizeof(frame));
  const int ret = MV_CC_GetImageBuffer(handle_, &frame, timeout_ms);
  if (ret != MV_OK) {
    return false;
  }

  bool ok = false;
  const MV_FRAME_OUT_INFO_EX & info = frame.stFrameInfo;
  if (frame.pBufAddr != nullptr && info.nWidth > 0 && info.nHeight > 0) {
    bgr.create(static_cast<int>(info.nHeight), static_cast<int>(info.nWidth), CV_8UC3);

    MV_CC_PIXEL_CONVERT_PARAM_EX cvt;
    std::memset(&cvt, 0, sizeof(cvt));
    cvt.nWidth = info.nWidth;
    cvt.nHeight = info.nHeight;
    cvt.enSrcPixelType = info.enPixelType;                 // 实际采集格式（如 BayerRG8）
    cvt.pSrcData = frame.pBufAddr;
    cvt.nSrcDataLen = info.nFrameLen;
    cvt.enDstPixelType = PixelType_Gvsp_BGR8_Packed;       // 目标: BGR8
    cvt.pDstBuffer = bgr.data;
    cvt.nDstBufferSize = static_cast<unsigned int>(bgr.total() * bgr.elemSize());
    ok = (MV_CC_ConvertPixelTypeEx(handle_, &cvt) == MV_OK);
    if (!ok) {
      RCLCPP_ERROR(
        logger_, "MV_CC_ConvertPixelTypeEx 失败(源格式 0x%x -> BGR8)",
        static_cast<unsigned int>(info.enPixelType));
    }
  }

  const int fret = MV_CC_FreeImageBuffer(handle_, &frame);
  if (fret != MV_OK) {
    RCLCPP_WARN(logger_, "MV_CC_FreeImageBuffer 失败, 错误码 0x%x", fret);
  }
  return ok;
}

bool HikCamera::setExposureTime(double exposure_time_us)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return applyExposureTime(exposure_time_us);
}

bool HikCamera::setGain(double gain_db)
{
  std::lock_guard<std::mutex> lock(mutex_);
  return applyGain(gain_db);
}

double HikCamera::exposureTime()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (handle_ == nullptr) {
    return -1.0;
  }
  MVCC_FLOATVALUE cur = {};
  if (MV_CC_GetFloatValue(handle_, "ExposureTime", &cur) != MV_OK) {
    return -1.0;
  }
  return static_cast<double>(cur.fCurValue);
}

double HikCamera::gain()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (handle_ == nullptr) {
    return -1.0;
  }
  MVCC_FLOATVALUE cur = {};
  if (MV_CC_GetFloatValue(handle_, "Gain", &cur) != MV_OK) {
    return -1.0;
  }
  return static_cast<double>(cur.fCurValue);
}

}  // namespace mv_camera
