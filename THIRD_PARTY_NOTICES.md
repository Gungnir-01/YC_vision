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
