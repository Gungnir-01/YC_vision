# models

训练好的 YOLO 检测模型放在这里，供 `configs/sentry_hik_yolo.yaml` 的 `detector.yolo.model` 加载。仓库不包含训练好的权重。

期望目录示例（以当前 NUC 部署的 768×768 输入为例）：

```text
models/armor_obb_mnv3s_768/
  armor_obb.xml          # OpenVINO IR（C++ 实际加载的文件）
  armor_obb.bin          # OpenVINO IR 权重
  armor_obb.onnx         # 训练机导出的 ONNX，可选留存
  armor_obb.manifest.json # 类别顺序、输入输出 shape、指标、哈希
```

导出/转换步骤见 `docs/YOLO插件训练与部署.md`。启动时 C++ 会校验 IR 的输入/输出 shape 和类别数与 `detector.yolo` 配置一致；模型文件和运行时 OpenVINO 库都不随 git 提交。

公开数据预训练模型（Bootstrap，非最终部署）当前放在：

```text
models/pretrain_rmcv_768/
  armor_obb_openvino.xml  # 768x768 IR
  armor_obb_openvino.bin
  armor_obb.onnx
  armor_obb.manifest.json
```

对应试验配置为 `configs/sentry_hik_yolo_pretrain.yaml`。它只用于公共数据链路/自动标注试验；
最终部署路径仍是 `models/armor_obb_mnv3s_768/armor_obb.xml` 和 `configs/sentry_hik_yolo.yaml`。
预训练来源、许可与指标见 `training/armor_obb/PRETRAIN_RMCV.md`。
