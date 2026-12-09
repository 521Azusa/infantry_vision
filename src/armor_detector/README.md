# armor_detector — 装甲板检测节点

步兵自瞄视觉的核心检测模块：订阅相机图像，输出一帧内**全部**装甲板的位姿与属性
（单目标筛选与去重在 `armor_tracker`）。支持两条检测路径：

- **融合路径**（`use_yolo=true`，默认）：YOLO ONNX 粗定位 + 灯条 ROI 精修四角点（Z_LION 思路）；
- **传统路径**（`use_yolo=false`，或 YOLO 模型缺失时自动回退）：纯灯条二值化 + 两两配对兜底。

环境无 OpenVINO/TensorRT，YOLO 推理使用 `cv::dnn::readNetFromONNX`（CPU）。

## 1. 检测流程图（文字版）

```
/image_raw (BGR8, SensorDataQoS)
    │
    ├──────────────────────────────┬──────────────────────────────┐
    │  融合路径 use_yolo=true       │  传统路径 use_yolo=false      │
    │                              │                              │
    │  letterbox 640×640           │  灰度 → binary_thres 二值化   │
    │  → YOLO ONNX forward         │  → 形态学 3×3 开闭            │
    │  → conf 0.25 + NMS 0.45      │  → findContours 提取灯条      │
    │  → 粗框 (类别 0~9)           │     (几何筛选 + R和 vs B和    │
    │      │                       │      判颜色)                 │
    │      │ 每个粗框:             │      │                        │
    │      │  左右侧灯条 ROI       │      │ 两两配对:               │
    │      │  (框宽×0.35)         │      │  长度比 ≥ min_light_ratio│
    │      │  灰度二值化+findContours│     │  中心距/灯长 ∈ [min,max]│
    │      │  几何筛选+取最近灯条  │      │  连线倾角 < 35°          │
    │      │      │               │      │  两灯条同色              │
    │      │  两端点亚像素修正    │      │      │                   │
    │      │  → 四角点 TL,TR,BR,BL│      │  → 四角点 = 灯条端点     │
    │      │  灯条缺失: light_loss │      │  → (可选) MLP 数字分类   │
    │      │  =true, 用框四角     │      │      │                   │
    └──────┴──────────┬───────────┴──────┴──────────┬──────────────┘
                      ▼                             │
        统一收尾 (finalize)                          │
        1) 敌方颜色过滤: 保留敌方(编码相反, 见下)     │
           armor.color != /gimbal_state.detect_color │
        2) cv::solvePnP(IPPE)                        │
           模型点: 小 ±0.0675/±0.0275 m             │
                  大 ±0.1125/±0.0275 m              │
           (type: 融合路径按框宽高比 >2.5 判大;      │
            传统路径按中心距归一化 ≥ center_dist_mid) │
                      │                             │
                      ▼                             │
        /detector/armors (Armors, stamp=图像时间戳) │
        /detector/debug_image (debug=true 时)  ◄────┘
```

辅助输入：

- `/camera_info`：**一次性读取**构造 PnP 后立即退订（未收到前不发布检测结果）；
- `/gimbal_state`：取 `detect_color` 敌方颜色（**话题获取，不是参数**）。

## 2. 话题与坐标系

| 方向 | 话题 | 类型 | QoS |
|---|---|---|---|
| 订 | `/image_raw` | `sensor_msgs/Image` (BGR8) | SensorDataQoS |
| 订 | `/camera_info` | `sensor_msgs/CameraInfo` | SensorDataQoS（读一次后退订） |
| 发 | `/detector/armors` | `infantry_interfaces/Armors` | SensorDataQoS |
| 发 | `/detector/debug_image` | `sensor_msgs/Image` (BGR8, `debug=true`) | SensorDataQoS |
| 订 | `/gimbal_state` | `infantry_interfaces/GimbalState` | 默认 QoS (depth 10) |

- `Armors.header.stamp` = 图像帧时间戳；`pose` 在 **camera_optical_frame**（x 右 y 下 z 前）。
- 颜色编码：`Armor.color` **0=蓝 1=红**；`GimbalState.detect_color`（敌方颜色）**0=红 1=蓝**。
  两条消息编码相反，因此**保留敌方**的条件是 `armor.color != detect_color`
  （即 erase `armor.color == detect_color`，见 `detector.cpp::finalize`）：
  敌红(detect=0) 保留 color=1，敌蓝(detect=1) 保留 color=0。

## 3. 两条路径说明

### 融合路径（默认，`use_yolo=true`）

1. **YOLO 粗定位**：letterbox 等比缩放到 640×640（灰边 114），`blobFromImage`
   归一化后 forward；解析 `[1,N,5+nc]`（v5，含 obj）与 `[1,4+nc,N]`（v8，自动转置）
   两种排布，`conf_thres=0.25` 过滤后 `cv::dnn::NMSBoxes`（IoU 0.45）去重；
   坐标反变换回原图并裁剪到图像内。
2. **灯条 ROI 精修**：对每个粗框，左右各取 **框宽×0.35** 的 ROI（垂直方向上下各扩 10%），
   ROI 内灰度二值化 + 3×3 开运算 + `findContours`，按灯条几何筛选
   （短边/长边 ∈ [`light.min_ratio`, `light.max_ratio`]、倾角 < `light.max_angle`、面积合理），
   取**离框中心最近**的有效灯条；两灯条端点做 `cornerSubPix` 亚像素修正，
   组成 `TL,TR,BR,BL` 四角点。
3. **灯条缺失**：任一侧找不到有效灯条 → `light_loss=true`，四角点直接用 YOLO 框四角
   （精度较低，`Armor.light_loss` 标记给 tracker）。
4. **属性**：类别 0~9 → 颜色/编号（类别表见下）、`type` 由框宽高比 `>2.5` 判大装甲。
5. **模型缺失**：`model_path` 为空或文件不存在 → 打 **WARN 并自动回退传统路径**。

**YOLO 类别表**（训练时对齐，详见 `config/models/README.md`）：

| id | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 |
|---|---|---|---|---|---|---|---|---|---|---|
| 含义 | 蓝英雄 | 蓝哨兵 | 蓝步兵 | 蓝前哨 | 蓝基地 | 红英雄 | 红哨兵 | 红步兵 | 红前哨 | 红基地 |
| `Armor.number` | 1 | 6 | 3 | 7 | 8 | 1 | 6 | 3 | 7 | 8 |

### 传统路径（`use_yolo=false`，或 YOLO 模型缺失时兜底）

1. 灰度 → 固定阈值 `binary_thres`（默认 80）→ 形态学 3×3 **开闭** → `findContours`；
2. 灯条筛选：几何条件同上 + **颜色**（轮廓内 R 通道和 vs B 通道和判红蓝）；
3. 两两配对：两灯条同色、长度比 ≥ `armor.min_light_ratio`、
   中心距/灯长 ∈ [`armor.center_dist_min`, `armor.center_dist_max`]（用平均灯长归一化；
   ≥ `armor.center_dist_mid` 判大装甲）、连线倾角 < `armor.max_angle`；
4. 数字分类（可选）：四角点透视变换 **20×28 灰度** → MLP ONNX → softmax，
   置信度 ≥ `classifier_thres` 才写入 `number`；**模型不存在则 `number=0` 并继续**。

两条路径最后统一：敌方颜色过滤 → `cv::solvePnP(SOLVEPNP_IPPE)` 解算位姿 → 发布。

## 4. 参数表（`infantry_bringup/config/detector.yaml`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `debug` | `false` | true 时发布 `/detector/debug_image` |
| `use_yolo` | `true` | true=融合路径，false=传统路径 |
| `model_path` | `""` | YOLO ONNX 路径；空/不存在 → WARN + 回退传统路径 |
| `conf_thres` | `0.25` | YOLO 置信度阈值 (0~1) |
| `nms_thres` | `0.45` | NMS IoU 阈值 (0~1) |
| `binary_thres` | `80` | 灰度二值化阈值 (0~255)，按场地光照调 |
| `classifier_model_path` | `""` | 数字分类 MLP ONNX；空/不存在 → `number=0` 继续 |
| `classifier_thres` | `0.7` | 数字分类置信度阈值 (0~1) |
| `light.min_ratio` | `0.1` | 灯条短边/长边 下限 |
| `light.max_ratio` | `0.4` | 灯条短边/长边 上限 |
| `light.max_angle` | `40.0` | 灯条相对竖直最大倾角 (度) |
| `armor.min_light_ratio` | `0.7` | 两灯条长度比下限 (短/长) |
| `armor.center_dist_min` | `0.8` | 中心距/灯长 下限（平均灯长归一化） |
| `armor.center_dist_max` | `5.5` | 中心距/灯长 上限（同上） |
| `armor.center_dist_mid` | `3.2` | 小/大装甲分界（≥ 判大） |
| `armor.max_angle` | `35.0` | 两灯条连线与水平方向最大夹角 (度) |

> `detect_color` **不是参数**：由节点订阅 `/gimbal_state` 实时获取。

## 5. 你需要做的改动

1. **训练并放置 YOLO 模型**（融合路径的前提）：
   按 `config/models/README.md` 用 ultralytics 标注/训练/导出
   `yolo export model=best.pt format=onnx imgsz=640`，把 ONNX 放到
   `config/models/`（或任意路径），在 `detector.yaml` 填 `model_path`。
   在模型就位前节点会自动走传统路径，功能不受影响。
2. **按场地光调 `binary_thres` 和相机曝光**：
   传统路径（以及融合路径的 ROI 精修）都依赖固定阈值二值化。
   先按 architecture 约定把曝光调到"不误识别前提下尽量高"（默认 3000µs、增益 0），
   再用 `/detector/debug_image` 左下角的二值缩略图把 `binary_thres` 调到
   灯条完整、背景干净（夜间/白天场地差异大，需重调）。
3. **核对装甲板尺寸（2027 规则）**：
   当前 PnP 模型点为小装甲 ±0.0675/±0.0275 m（135×55 mm）、
   大装甲 ±0.1125/±0.0275 m（225×55 mm），与 `docs/architecture.md` §3 一致。
   上场前对照《RoboMaster 2027 机甲大师高校系列赛机器人制作规范》复核灯条发光中心
   实际间距；若规则改版，修改 `pnp_solver.cpp` 中的 `kSmallHalfW/kLargeHalfW/kHalfH`。
4. **数字分类器可选**：
   传统路径需要识别数字时，自训 20×28 灰度 MLP 并导出 ONNX，填
   `classifier_model_path`；不配置也能跑（`number=0`，tracker 仍可跟踪，
   只是丢失编号信息）。融合路径的编号直接来自 YOLO 类别，无需该模型。
5. **相机内参必须标定**：
   `/camera_info` 来自 `mv_camera`，模板内参（fx=fy=1807, 1440×1080）是占位值，
   未标定前 PnP 距离不可信。

## 6. 目录结构

```
armor_detector/
├── CMakeLists.txt / package.xml
├── README.md
├── config/models/README.md        # 模型导出与标注说明
├── include/armor_detector/
│   ├── detector.hpp               # 主接口 + Light/Armor/参数结构
│   ├── yolo_detector.hpp          # YOLO ONNX 粗定位
│   ├── light_refiner.hpp          # 灯条几何筛选 + ROI 精修
│   ├── pnp_solver.hpp             # 3D 模型点 + solvePnP(IPPE)
│   └── number_classifier.hpp      # 可选数字分类 (MLP ONNX)
└── src/
    ├── detector.cpp               # 融合/传统双路径主流程
    ├── yolo_detector.cpp
    ├── light_refiner.cpp
    ├── pnp_solver.cpp
    ├── number_classifier.cpp
    └── detector_node.cpp          # ROS 节点 armor_detector
```
