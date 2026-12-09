// armor_detector/detector.hpp
// 装甲板检测器主接口: 融合路径 (YOLO 粗定位 + 灯条 ROI 精修) 与传统路径 (纯灯条) 双通道
// 输出一帧内全部装甲板检测结果 (不做单目标筛选, 筛选在 armor_tracker)
#pragma once

#include <opencv2/core.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace armor_detector
{

// 颜色编码 (与 infantry_interfaces 保持一致):
//   Armor.color: 0=蓝方 1=红方
//   GimbalState.detect_color (敌方颜色): 0=红 1=蓝
constexpr int COLOR_BLUE = 0;
constexpr int COLOR_RED = 1;
constexpr int COLOR_UNKNOWN = 2;  // 过曝白核 R≈B 时颜色不可信 (不做敌我过滤)

// 灯条几何筛选参数 (light.*)
struct LightParams
{
  double min_ratio{0.1};    // 灯条短边/长边 下限
  double max_ratio{0.4};    // 灯条短边/长边 上限
  double max_angle{40.0};   // 灯条相对竖直方向最大倾角 (度)
};

// 装甲板配对参数 (armor.*), 中心距均用两灯条平均长度归一化
struct ArmorParams
{
  double min_light_ratio{0.7};     // 两灯条长度比下限 (短/长)
  double center_dist_min{0.8};     // 中心距/灯长 下限
  double center_dist_max{5.5};     // 中心距/灯长 上限
  double center_dist_mid{3.2};     // 小/大装甲板分界 (>= 为大装甲)
  double max_angle{35.0};          // 两灯条连线与水平方向最大夹角 (度)
  double max_tilt_diff{20.0};      // 两灯条方向夹角上限 (度): 同板灯条近似平行,
                                   //   跨装甲误配对(主灯条+侧装甲灯条)方向不同
  double max_rect_diff{0.5};       // 上端距/下端距相对差上限: 真装甲投影近似矩形
};

// 单条灯条 (由 minAreaRect 轮廓拟合)
struct Light
{
  cv::RotatedRect rect;    // 轮廓 minAreaRect
  cv::Point2f top;         // 上端点 (上两点均值, 亚像素可 refine)
  cv::Point2f bottom;      // 下端点
  cv::Point2f center;      // 中心
  double length{0.0};      // 灯条长度 (端点距离)
  double width{0.0};       // 灯条宽度 (短边)
  double tilt_angle{0.0};  // 相对竖直方向倾角 (度)
  double area{0.0};        // 轮廓面积
  int color{COLOR_BLUE};   // 灯条颜色 (轮廓内 R 和 vs B 和)
};

// 单块装甲板检测结果 (内部表示, 随后转换为 infantry_interfaces/msg/Armor)
struct Armor
{
  Light left_light;    // 左灯条 (融合/传统路径均有效)
  Light right_light;   // 右灯条
  cv::Point2f center;  // 装甲板中心 (像素)

  int type{0};            // 0=小装甲板 1=大装甲板
  int color{COLOR_BLUE};  // 0=蓝方 1=红方
  uint8_t number{0};      // 0=未知 1=英雄 2=工程 3/4/5=步兵 6=哨兵 7=前哨 8=基地
  float confidence{1.f};  // YOLO 置信度 (传统路径恒为 1)
  bool light_loss{false}; // 灯条精修失败 (true 时四角点直接来自 YOLO 框, 精度较低)

  // 精修四角点, 顺序 TL,TR,BR,BL (亚像素)
  std::vector<cv::Point2f> corners;

  // PnP 结果 (camera_optical_frame), pose_valid=false 表示尚未获得相机内参或解算失败
  bool pose_valid{false};
  cv::Mat rvec;                     // 旋转向量 (3x1, CV_64F)
  cv::Mat tvec;                     // 平移向量 (3x1, CV_64F, 单位 m)
  double distance_to_center{0.0};   // 到图像中心的像素距离

  cv::Mat number_img;  // 数字分类 ROI (传统路径, 可能为空)
};

// YOLO 类别 → Armor.number 映射
// 类别表 (用户训练时对齐, 见 README / config/models/README.md):
//   0=hero(英雄) 1=sentry(哨兵) 2=infantry(步兵) 3=outpost(前哨) 4=base(基地)  蓝方
//   5~9 同序红方
// Armor.number: 1=英雄 2=工程 3/4/5=步兵 6=哨兵 7=前哨 8=基地
inline uint8_t yoloClassToNumber(int cls)
{
  static constexpr uint8_t kTable[5] = {1, 6, 3, 7, 8};  // hero,sentry,infantry,outpost,base
  const int c = (cls < 5) ? cls : cls - 5;
  if (c < 0 || c > 4) {
    return 0;
  }
  return kTable[c];
}

// YOLO 类别 → 颜色 (0-4 蓝方, 5-9 红方)
inline int yoloClassToColor(int cls)
{
  if (cls < 0 || cls > 9) {
    return COLOR_BLUE;
  }
  return (cls < 5) ? COLOR_BLUE : COLOR_RED;
}

class YoloDetector;         // 前置声明 (见 yolo_detector.hpp)
class LightRefiner;         // 前置声明 (见 light_refiner.hpp)
class PnPSolver;            // 前置声明 (见 pnp_solver.hpp)
class NumberClassifier;     // 前置声明 (见 number_classifier.hpp)

class Detector
{
public:
  // 全部参数 (与 detector.yaml / declare_parameter 一一对应)
  struct Options
  {
    bool use_yolo{true};                        // true=融合路径, false=纯传统路径
    std::string model_path;                     // YOLO ONNX 路径 (不存在则回退传统路径)
    double conf_thres{0.25};                    // YOLO 置信度阈值
    double nms_thres{0.45};                     // NMS IoU 阈值
    int binary_thres{80};                       // 灰度二值化阈值 (0~255)
    std::string classifier_model_path;          // 数字分类 MLP ONNX 路径 (可选)
    double classifier_thres{0.7};               // 数字分类置信度阈值
    LightParams light;                          // 灯条几何筛选参数
    ArmorParams armor;                          // 装甲板配对参数
    bool debug{false};                          // 是否绘制调试图
  };

  explicit Detector(const Options & opt);
  ~Detector();

  Detector(const Detector &) = delete;
  Detector & operator=(const Detector &) = delete;

  // 敌方颜色 (来自 /gimbal_state detect_color), 单帧回调线程安全
  void setDetectColor(int color) {detect_color_.store(color);}

  // camera_info 一次性到达后构造 PnP (构造后不可再变)
  void setCameraInfo(const cv::Mat & camera_matrix, const cv::Mat & dist_coeffs);

  // 是否已获得相机内参 (未获得时不发布检测结果)
  bool cameraReady() const {return pnp_solver_ != nullptr;}

  // 是否实际走融合路径 (use_yolo=true 且模型加载成功)
  bool usingYolo() const {return use_fusion_;}

  // 检测入口: 输入 BGR8 图像; debug_image 非空时绘制调试图
  std::vector<Armor> detect(const cv::Mat & bgr, cv::Mat * debug_image = nullptr);

private:
  // 融合路径: YOLO 粗定位 → 左右灯条 ROI 精修 → 四角点
  std::vector<Armor> detectFusion(const cv::Mat & bgr, cv::Mat * debug_image);

  // 传统路径: 二值化 → 形态学 → 灯条 → 两两配对 → (可选)数字分类
  std::vector<Armor> detectTraditional(const cv::Mat & bgr, cv::Mat * debug_image);

  // 两两配对 (长度比 / 中心距归一化 / 连线倾角), 输出全部通过筛选的组合
  std::vector<Armor> matchLights(const std::vector<Light> & lights) const;

  // 统一收尾: 敌方颜色过滤 + PnP 解算 + 调试图绘制
  void finalize(std::vector<Armor> & armors, cv::Mat * debug_image);

  Options options_;

  std::unique_ptr<YoloDetector> yolo_;          // YOLO 粗定位 (可能为空)
  std::unique_ptr<LightRefiner> light_refiner_; // 灯条提取/精修
  std::unique_ptr<PnPSolver> pnp_solver_;       // PnP (获得 camera_info 后有效)
  std::unique_ptr<NumberClassifier> classifier_; // 数字分类器 (可选, 可能为空)

  bool use_fusion_{false};        // 实际生效的路径: true=融合, false=传统
  // /gimbal_state.detect_color 原始值 (0=红 1=蓝), 未经转换, 默认 0
  std::atomic<int> detect_color_{0};
};

}  // namespace armor_detector
