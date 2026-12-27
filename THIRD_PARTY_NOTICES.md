# Third-party notices

本仓库的架构与部分实现参考/改编自同济大学 SuperPower 的 `sp_vision_25` 开源项目：

- 项目：sp_vision_25
- 版权：Copyright (c) 2025 TongjiSuperPower
- 许可：MIT License
- 参考内容：四层架构、传统视觉检测、PnP 解算、SP 云台协议/CRC16、数学/弹道/线程安全队列/EKF/日志/YAML/图像工具等。
- 本仓库已按第一年需求重写/裁剪，并以 C++17 + OpenCV + 标准库实现；未直接包含其 OpenVINO、buff、omniperception、TinyMPC 等模块。

```
MIT License

Copyright (c) 2025 TongjiSuperPower

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

---

弹道线性空气阻力模型的形式与 `air_resistance_k` 经验值范围参考自 `Climber_Vision_26-main`：

- 项目：Climber_Vision_26（CCZU-Climber）
- 版权：Copyright (c) 2026 CCZU-Climber
- 许可：MIT License
- 参考内容：线性阻力弹道模型形式、`AirResistTrajectory` 接口概念、`air_resistance_k` 经验值范围。
- 本仓库未使用其 Ceres/Eigen 实现，根求解器为独立编写的扫描 + 二分；弹道方程属于公开物理模型。

```
MIT License

Copyright (c) 2026 CCZU-Climber

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

---

YOLO 装甲检测插件的训练/导出脚本（`training/armor_obb/`）依赖以下上游项目；本仓库不内嵌这些项目的源码，训练机通过 Python 包管理器安装：

- **Ultralytics**（`ultralytics==8.4.255`）：训练/验证/导出流程、YOLOv8-OBB 检测头与 `TorchVision` 自定义层接口。
  - 许可：**GNU Affero General Public License v3.0 (AGPL-3.0)**。
  - 上游许可：<https://github.com/ultralytics/ultralytics/blob/main/LICENSE>
  - 影响：直接使用其训练/导出代码或衍生模型时需遵守 AGPL-3.0；如果将来对外分发训练脚本、模型或提供网络服务，需先确认/履行相应义务，或改用自研训练实现。
- **TorchVision**：MobileNetV3-Small 结构与可选的 ImageNet 预训练权重。
  - 许可：BSD-3-Clause。
  - 上游许可：<https://github.com/pytorch/vision/blob/main/LICENSE>
- **OpenVINO Runtime**：NUC 上的 C++ 推理运行时（用户级安装，未随仓库分发）。
  - 许可：Apache-2.0。
  - 上游许可：<https://github.com/openvinotoolkit/openvino/blob/master/LICENSE>
- **ONNX / ONNX Runtime / PyTorch**：仅训练机导出与校验使用，许可分别为 Apache-2.0、MIT、BSD-3-Clause（以各自上游为准）。

---

**RoboMaster 装甲板公开数据集 `rmcv/armor`**（仅用于可选的公开数据预训练，不随仓库分发图像）：

- 数据集：<https://huggingface.co/datasets/rmcv/armor>（2026-12-27 获取）。
- 维护者与来源：`qdu_damo`、`qdu_gimbal_0507`、`qdu_gimbal_0509` 由青岛大学拍摄/标注（2026）；`mixed_armor` 由 ARTINX 汇总（2021–2025）。
- 许可：各来源按 `sources.csv` 分别授权；上列四个来源均登记为 **CC-BY-4.0**（`mixed_armor` 的 CC-BY-4.0 仅覆盖其整理后的标注，原始图像版权无法逐一确认，数据集维护者标注为仅供研究使用）。使用/再分发前请阅读数据集内 `LICENSE.md`、`README.md` 第 8 节和 `sources.csv`，并按要求注明 team/origin。
- 本仓库只使用该数据集做内部预训练；不提交、不再分发其图像。最终部署模型以本队自采并标注的数据为准。
- 公开数据源与 `rmcv/armor` 的 `tools/` 文档采用 MIT；数据集中的 `qdu_*` 图像/标签为 CC-BY-4.0。
- 机器人/装甲尺寸映射依据：《RoboMaster 2025 机甲大师高校系列赛机器人制作规范手册 V1.2.0》中裁判系统机载端配置（英雄 4 块大装甲、工程/步兵/哨兵小装甲）；该手册仅用于核对标签映射，未随仓库分发。
