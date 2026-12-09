# 模型文件放置说明 (config/models/)

本目录存放检测器用到的 ONNX 模型（**不会随仓库分发，需自行训练/导出后放进来**）：

| 文件 | 用途 | 对应参数 |
|---|---|---|
| `armor_yolo.onnx`（名称自定） | YOLO 装甲板粗定位（融合路径） | `model_path` |
| `mlp_number.onnx`（名称自定） | 数字分类 MLP（传统路径可选） | `classifier_model_path` |

节点启动时若 `model_path` 为空或文件不存在，会打 **WARN 并自动回退传统灯条路径**；
数字分类器缺失只会让 `Armor.number` 恒为 0，检测流程不受影响。

---

## 1. YOLO 模型导出 (ultralytics)

环境要求: `pip install ultralytics`（Python ≥ 3.8，无需 GPU）。

```bash
# 用官方预训练权重验证导出流程 (类别是 COCO 80 类, 仅供跑通流程, 不能直接用于比赛)
yolo export model=yolov8n.pt format=onnx imgsz=640

# 用自训权重导出 (推荐, 类别需与下方类别表对齐)
yolo export model=runs/detect/armor_v8/weights/best.pt format=onnx imgsz=640
```

导出参数说明：

- `imgsz=640`：与节点内 letterbox 到 640×640 一致，**必须一致**。
- 导出后把 `best.onnx` 改名（如 `armor_yolo.onnx`）放到本目录，再把 `model_path`
  填成它的绝对路径（或 install 空间内的 share 路径）。

节点解析兼容两种输出排布：

- YOLOv5 风格 `[1, N, 5+nc]`（xywh + obj + classes）；
- YOLOv8 风格 `[1, 4+nc, N]`（无 obj，节点内自动转置）。

**nc 必须为 10**（类别表 0~9）；其他通道数会按 `5+nc` 兜底解析并告警一次。

## 2. 类别表（训练时必须对齐）

| class id | 含义 | Armor.number |
|---|---|---|
| 0 | 蓝方 英雄 hero | 1 |
| 1 | 蓝方 哨兵 sentry | 6 |
| 2 | 蓝方 步兵 infantry | 3 |
| 3 | 蓝方 前哨 outpost | 7 |
| 4 | 蓝方 基地 base | 8 |
| 5 | 红方 英雄 hero | 1 |
| 6 | 红方 哨兵 sentry | 6 |
| 7 | 红方 步兵 infantry | 3 |
| 8 | 红方 前哨 outpost | 7 |
| 9 | 红方 基地 base | 8 |

- ultralytics 的 `data.yaml` 中 `names` 顺序即 class id 顺序，按上表写：
  ```yaml
  names:
    0: blue_hero
    1: blue_sentry
    2: blue_infantry
    3: blue_outpost
    4: blue_base
    5: red_hero
    6: red_sentry
    7: red_infantry
    8: red_outpost
    9: red_base
  ```
- 步兵若需区分 3/4/5 号，可把 infantry 拆成三个类（此时 nc≠10，需要同步修改
  `yolo_detector.hpp` 的 `kNumClasses` 与类别表）。

## 3. 数据标注建议

- **标注形式**：普通矩形框即可（YOLO 格式），框住整块装甲板（包含两条灯条）。
  节点不依赖四点标注——精修四角点由灯条 ROI 在线提取，标注框只需覆盖灯条区域。
- **框的宽高比**：小装甲 ≈ 2.45，大装甲 ≈ 4.1；节点按 `w/h > 2.5` 判大小装甲，
  标注时尽量贴合装甲板外沿，避免过大导致比例失真。
- **样本多样性**：
  - 距离近/远、倾斜（正对/侧对/俯仰）、部分遮挡、灯条过曝/欠曝都要有；
  - 红蓝双方都要有（类别表要求），白天/夜间/不同场地光照分批采集；
  - 负样本（背景、观众席、灯光、非装甲板金属件）按 5%~10% 比例混入。
- **数量参考**：每类 ≥ 300 张起步，整板（含负样本）3000+ 张较稳；
  可用 Mosaic/Augment 提升小目标召回。
- **训练**：
  ```bash
  yolo detect train data=armor.yaml model=yolov8s.pt imgsz=640 epochs=200 batch=16
  ```

## 4. 数字分类 MLP (可选)

传统路径的数字分类器可用 PyTorch 训练一个小型 MLP：

- 输入：装甲板数字区透视变换后的 **20×28 单通道灰度图**（除以 255 归一化），
  展平为 560 维；
- 输出：8 类（对应数字 "1"~"8"，`index i → number i+1`），可另加 negative 类
  （negative 会因 `index ≥ 8` 被判为 number=0）；
- 导出 ONNX 后放到本目录，填 `classifier_model_path`；
- 置信度低于 `classifier_thres`（默认 0.7）时 `number=0`，不影响检测与 PnP。
