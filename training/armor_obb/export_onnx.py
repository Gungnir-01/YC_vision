#!/usr/bin/env python3
"""Export the MobileNetV3-Small + YOLOv8-OBB detector to fixed-shape ONNX.

What this script guarantees (and verifies):
  * ONNX opset 12, fixed batch 1, fixed input ``images`` [1, 3, 960, 960] float32;
  * one raw output ``output0`` [1, 9, 18900] float32 (no NMS / no top-k embedded);
  * channel layout: 4 decoded OBB box values ``cx, cy, w, h`` (pixels in the
    960x960 letterboxed input), 4 sigmoid class scores in the fixed order
    ``blue_small, blue_big, red_small, red_big``, 1 angle in radians
    (``[-pi/4, 3pi/4)``);
  * a ``manifest.json`` next to the ONNX file describing the class order,
    preprocessing, output semantics/decoding, versions and SHA-256 hashes;
  * optional OpenVINO IR conversion (``--openvino``) and a short CPU latency
    benchmark (``--benchmark``) recorded in the manifest.

Usage::

    python training/armor_obb/export_onnx.py \
        --model runs/armor_obb/mnv3s_obb_960/weights/best.pt \
        --out exports/mnv3s_obb_960.onnx \
        --openvino --benchmark --threads 2

    # structural export from the YAML (random weights, no data/training needed)
    python training/armor_obb/export_onnx.py \
        --model training/armor_obb/yolov8-obb-mnv3s.yaml \
        --out /tmp/yc_obb_smoke/mnv3s_obb_960.onnx --openvino --benchmark
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import platform
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

os.environ.setdefault("YOLO_OFFLINE", "1")

from ultralytics_compat import configure_ultralytics_runtime  # noqa: E402

configure_ultralytics_runtime(verbose=True)

from mnv3_backbone import (  # noqa: E402
    CLASS_NAMES,
    IMAGENET_MEAN,
    IMAGENET_STD,
    NUM_CLASSES,
    OUTPUT_CHANNELS,
    OUTPUT_LAYOUT,
    STRIDES,
    TARGET_IMGSZ,
    anchor_counts,
    enforce_class_names,
    find_mnv3_backbone,
    num_anchors,
    register_mnv3_modules,
)

register_mnv3_modules()

import numpy as np  # noqa: E402
import torch  # noqa: E402

# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
ANGLE_MIN = -math.pi / 4
ANGLE_MAX = 3 * math.pi / 4


def sha256_file(path: str | Path, chunk_size: int = 1 << 20) -> str:
    """Return the hex SHA-256 of a file."""
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(chunk_size), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _file_record(path: str | Path, compute_sha256: bool = True) -> dict[str, Any]:
    p = Path(path)
    record: dict[str, Any] = {"path": str(p.resolve()), "bytes": p.stat().st_size}
    if compute_sha256:
        record["sha256"] = sha256_file(p)
    return record


def _version_dict() -> dict[str, Any]:
    versions: dict[str, Any] = {
        "python": platform.python_version(),
        "torch": torch.__version__,
        "torchvision": None,
        "ultralytics": None,
        "onnx": None,
        "onnxruntime": None,
        "openvino": None,
        "numpy": np.__version__,
    }
    for key, module_name in (
        ("torchvision", "torchvision"),
        ("ultralytics", "ultralytics"),
        ("onnx", "onnx"),
        ("onnxruntime", "onnxruntime"),
        ("openvino", "openvino"),
    ):
        try:
            module = __import__(module_name)
            versions[key] = getattr(module, "__version__", None)
        except Exception:
            pass
    return versions


def load_model(model_path: str | Path, strict_names: bool = True):
    """Load an OBB model from ``.pt`` checkpoint or ``.yaml`` config.

    ``register_mnv3_modules()`` must already have been called (module import
    does this) so checkpoint unpickling can resolve the custom backbone class.
    """
    path = Path(model_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"model not found: {path}")
    suffix = path.suffix.lower()
    if suffix in {".yaml", ".yml"}:
        from ultralytics.nn.tasks import OBBModel

        model = OBBModel(str(path), ch=3, nc=NUM_CLASSES, verbose=False)
        model.task = "obb"
        model.yaml["channels"] = 3
        source_kind = "yaml"
        random_init = True
        enforce_class_names(model, strict=False)
    elif suffix == ".pt":
        from ultralytics.nn.tasks import load_checkpoint

        model, _ckpt = load_checkpoint(str(path))
        model.task = "obb"
        source_kind = "checkpoint"
        random_init = False
        enforce_class_names(model, strict=strict_names)
        if not hasattr(model, "args") or not isinstance(model.args, dict):
            model.args = {}
    else:
        raise ValueError(f"--model must be a .pt checkpoint or a .yaml model config, got {path}")

    find_mnv3_backbone(model)  # fail loudly if this is not the MNV3S-OBB architecture
    head = model.model[-1]
    if int(head.nc) != NUM_CLASSES:
        raise ValueError(f"model head nc={head.nc}, expected {NUM_CLASSES}")
    strides = [int(round(float(s))) for s in model.stride.tolist()]
    if strides != list(STRIDES):
        raise ValueError(f"model strides {strides}, expected {list(STRIDES)}")
    return model, {"path": str(path), "kind": source_kind, "random_init": random_init}


def pytorch_reference_forward(model, imgsz: int, seed: int = 0):
    """Run the model in its ONNX-export inference mode on a deterministic input.

    Returns the model's output tensor pointing at the same layout as the
    exported ONNX (``[1, 4+nc+1, anchors]``); used to numerically verify the
    ONNX export and its channel ordering.
    """
    model.eval()
    head = model.model[-1]
    prev_export = getattr(head, "export", False)
    head.export = True
    head.dynamic = False
    generator = torch.Generator().manual_seed(int(seed))
    x = torch.rand(1, 3, imgsz, imgsz, generator=generator, dtype=torch.float32)
    with torch.no_grad():
        y = model(x)
    head.export = prev_export
    if isinstance(y, (tuple, list)):
        y = y[0]
    if not isinstance(y, torch.Tensor):
        raise TypeError(f"expected tensor output from export-mode forward, got {type(y).__name__}")
    expected = (1, OUTPUT_CHANNELS, num_anchors(imgsz))
    if tuple(y.shape) != expected:
        raise RuntimeError(f"PyTorch export-mode forward shape {tuple(y.shape)} != expected {expected}")
    return x.detach().cpu().numpy(), y.detach().cpu().numpy()


def export_onnx(
    model,
    out_path: str | Path,
    imgsz: int = TARGET_IMGSZ,
    opset: int = 12,
    simplify: bool = True,
) -> str:
    """Export ``model`` to a fixed-batch ONNX file at exactly ``out_path``."""
    from ultralytics.engine.exporter import Exporter

    out_path = Path(out_path).expanduser().resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    # Exporter writes next to model.pt_path (or yaml_file); point it at --out.
    model.pt_path = str(out_path)
    export_args = {
        "format": "onnx",
        "imgsz": int(imgsz),
        "batch": 1,
        "dynamic": False,
        "opset": int(opset),
        "simplify": bool(simplify),
        "nms": None,  # None = raw output, no embedded NMS (True would embed NMS)
        "device": "cpu",
        "verbose": False,
    }
    returned = Exporter(overrides=export_args)(model=model)
    returned_path = Path(returned).resolve()
    if returned_path != out_path:
        raise RuntimeError(f"exporter wrote {returned_path}, expected {out_path}")
    if not out_path.is_file() or out_path.stat().st_size == 0:
        raise RuntimeError(f"ONNX export failed: {out_path} missing/empty")
    return str(out_path)


def verify_onnx(
    onnx_path: str | Path,
    torch_input: np.ndarray,
    torch_output: np.ndarray,
    imgsz: int = TARGET_IMGSZ,
    max_abs_diff: float = 0.02,
    threads: int = 2,
) -> dict[str, Any]:
    """Validate the exported ONNX contract and numerically compare with PyTorch."""
    import onnx
    import onnxruntime as ort

    onnx_path = Path(onnx_path).resolve()
    errors: list[str] = []
    checks: dict[str, bool] = {}

    proto = onnx.load(str(onnx_path))
    opsets = {o.domain: int(o.version) for o in proto.opset_import}
    opset = opsets.get("", None)
    inputs = [
        {
            "name": i.name,
            "shape": [int(d.dim_value) for d in i.type.tensor_type.shape.dim],
            "dtype": onnx.TensorProto.DataType.Name(i.type.tensor_type.elem_type).lower(),
        }
        for i in proto.graph.input
    ]
    outputs = [
        {
            "name": o.name,
            "shape": [int(d.dim_value) for d in o.type.tensor_type.shape.dim],
            "dtype": onnx.TensorProto.DataType.Name(o.type.tensor_type.elem_type).lower(),
        }
        for o in proto.graph.output
    ]
    op_types = sorted({n.op_type for n in proto.graph.node})
    nms_nodes = sum(1 for n in proto.graph.node if n.op_type == "NonMaxSuppression")
    topk_nodes = sum(1 for n in proto.graph.node if n.op_type == "TopK")
    metadata = {p.key: p.value for p in proto.metadata_props}

    expected_in = [1, 3, int(imgsz), int(imgsz)]
    expected_out = [1, OUTPUT_CHANNELS, num_anchors(imgsz)]

    checks["opset_12"] = opset == 12
    checks["input_count_1"] = len(inputs) == 1
    checks["input_name_images"] = bool(inputs) and inputs[0]["name"] == "images"
    checks["input_shape"] = bool(inputs) and inputs[0]["shape"] == expected_in
    checks["input_dtype_float32"] = bool(inputs) and inputs[0]["dtype"] == "float"
    checks["output_count_1"] = len(outputs) == 1
    checks["output_name_output0"] = bool(outputs) and outputs[0]["name"] == "output0"
    checks["output_shape"] = bool(outputs) and outputs[0]["shape"] == expected_out
    checks["output_dtype_float32"] = bool(outputs) and outputs[0]["dtype"] == "float"
    checks["no_nms_nodes"] = nms_nodes == 0
    checks["no_topk_nodes"] = topk_nodes == 0
    checks["channel_count_is_nc_plus_5"] = expected_out[1] == NUM_CLASSES + 5
    checks["metadata_task_obb"] = metadata.get("task") == "obb"
    checks["metadata_head_obb"] = metadata.get("head") == "OBB"
    checks["metadata_end2end_false"] = str(metadata.get("end2end", "")).lower() in {"false", "0", "none", ""}
    checks["metadata_names"] = all(name in metadata.get("names", "") for name in CLASS_NAMES)
    if opset != 12:
        errors.append(f"ONNX opset is {opset}, expected 12")
    if not all(checks.values()):
        for key, ok in checks.items():
            if not ok:
                errors.append(f"ONNX contract check failed: {key}")

    # --- ONNX Runtime execution --------------------------------------------
    so = ort.SessionOptions()
    so.intra_op_num_threads = int(threads)
    so.inter_op_num_threads = 1
    session = ort.InferenceSession(str(onnx_path), sess_options=so, providers=["CPUExecutionProvider"])
    ort_inputs = session.get_inputs()
    ort_outputs = session.get_outputs()
    if len(ort_inputs) != 1 or len(ort_outputs) != 1:
        errors.append(f"ORT sees {len(ort_inputs)} inputs / {len(ort_outputs)} outputs, expected 1/1")
    input_name = ort_inputs[0].name
    output_name = ort_outputs[0].name
    y_onnx = session.run([output_name], {input_name: torch_input})[0]
    if tuple(y_onnx.shape) != tuple(expected_out):
        errors.append(f"ORT output shape {tuple(y_onnx.shape)} != expected {tuple(expected_out)}")

    # --- Numeric comparison with PyTorch ------------------------------------
    diff = np.abs(y_onnx.astype(np.float64) - torch_output.astype(np.float64))
    max_diff = float(diff.max()) if diff.size else float("nan")
    mean_diff = float(diff.mean()) if diff.size else float("nan")
    checks["pytorch_match"] = bool(max_diff <= max_abs_diff)
    if not checks["pytorch_match"]:
        errors.append(f"ONNX vs PyTorch max abs diff {max_diff:.6g} > tolerance {max_abs_diff}")

    # --- Output semantic checks --------------------------------------------
    cls_scores = y_onnx[0, 4 : 4 + NUM_CLASSES]
    angle = y_onnx[0, 4 + NUM_CLASSES]
    boxes = y_onnx[0, :4]
    finite = bool(np.isfinite(y_onnx).all())
    checks["outputs_finite"] = finite
    checks["class_scores_sigmoid_range"] = bool(cls_scores.min() >= -1e-6 and cls_scores.max() <= 1.0 + 1e-6)
    checks["angle_within_pi_range"] = bool(angle.min() >= ANGLE_MIN - 1e-3 and angle.max() <= ANGLE_MAX + 1e-3)
    checks["box_width_height_positive"] = bool((boxes[2] > 0).all() and (boxes[3] > 0).all())
    if not finite:
        errors.append("ONNX output contains NaN/Inf")
    if not checks["class_scores_sigmoid_range"]:
        errors.append(f"class score range [{cls_scores.min():.6f}, {cls_scores.max():.6f}] is outside sigmoid [0, 1]")
    if not checks["angle_within_pi_range"]:
        errors.append(
            f"angle range [{angle.min():.6f}, {angle.max():.6f}] is outside expected [{ANGLE_MIN:.6f}, {ANGLE_MAX:.6f}]"
        )
    if not checks["box_width_height_positive"]:
        errors.append("decoded box w/h are not all positive")

    return {
        "errors": errors,
        "checks": checks,
        "onnx_graph": {
            "opset": opset,
            "ir_version": int(proto.ir_version),
            "producer": f"{proto.producer_name} {proto.producer_version}".strip(),
            "inputs": inputs,
            "outputs": outputs,
            "op_types": op_types,
            "nms_nodes": nms_nodes,
            "topk_nodes": topk_nodes,
        },
        "onnx_metadata": metadata,
        "onnxruntime": {
            "version": ort.__version__,
            "providers": session.get_providers(),
            "input_names": [i.name for i in ort_inputs],
            "output_names": [o.name for o in ort_outputs],
            "input_shapes": [list(i.shape) for i in ort_inputs],
            "output_shapes": [list(o.shape) for o in ort_outputs],
            "output_dtype": str(y_onnx.dtype),
            "threads": int(threads),
        },
        "numeric": {
            "pytorch_vs_onnx_max_abs_diff": max_diff,
            "pytorch_vs_onnx_mean_abs_diff": mean_diff,
            "tolerance": float(max_abs_diff),
            "reference_input": f"deterministic torch.rand(1, 3, {imgsz}, {imgsz}) (CPU, seed fixed)",
        },
        "output_stats": {
            "box_min": [float(boxes[i].min()) for i in range(4)],
            "box_max": [float(boxes[i].max()) for i in range(4)],
            "class_score_min": float(cls_scores.min()),
            "class_score_max": float(cls_scores.max()),
            "angle_min": float(angle.min()),
            "angle_max": float(angle.max()),
        },
    }


def _benchmark_stats(latencies_s: list[float], threads: int, warmup: int) -> dict[str, Any]:
    arr = np.asarray(latencies_s, dtype=np.float64) * 1000.0
    return {
        "device": "CPU",
        "threads": int(threads),
        "warmup_runs": int(warmup),
        "measured_runs": int(len(arr)),
        "mean_ms": round(float(arr.mean()), 3),
        "median_ms": round(float(np.median(arr)), 3),
        "min_ms": round(float(arr.min()), 3),
        "max_ms": round(float(arr.max()), 3),
        "p90_ms": round(float(np.percentile(arr, 90)), 3),
    }


def benchmark_onnxruntime(
    onnx_path: str | Path, imgsz: int = TARGET_IMGSZ, threads: int = 2, iters: int = 20, warmup: int = 3
) -> dict[str, Any]:
    """Short CPU latency benchmark of the ONNX model with ``threads`` intra-op threads."""
    import onnxruntime as ort

    so = ort.SessionOptions()
    so.intra_op_num_threads = int(threads)
    so.inter_op_num_threads = 1
    so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    session = ort.InferenceSession(str(onnx_path), sess_options=so, providers=["CPUExecutionProvider"])
    input_name = session.get_inputs()[0].name
    x = np.random.default_rng(0).random((1, 3, imgsz, imgsz)).astype(np.float32)
    for _ in range(warmup):
        session.run(None, {input_name: x})
    latencies: list[float] = []
    for _ in range(iters):
        t0 = time.perf_counter()
        session.run(None, {input_name: x})
        latencies.append(time.perf_counter() - t0)
    return _benchmark_stats(latencies, threads, warmup) | {"backend": "onnxruntime", "version": ort.__version__}


def convert_to_openvino(
    onnx_path: str | Path, xml_path: str | Path, imgsz: int = TARGET_IMGSZ, threads: int = 2
) -> dict[str, Any]:
    """Convert the ONNX model to FP32 OpenVINO IR (``.xml`` + ``.bin``) and verify it."""
    import openvino as ov

    onnx_path = Path(onnx_path).resolve()
    xml_path = Path(xml_path).expanduser().resolve()
    xml_path.parent.mkdir(parents=True, exist_ok=True)
    bin_path = xml_path.with_suffix(".bin")

    ov_model = ov.convert_model(str(onnx_path))
    ov.save_model(ov_model, str(xml_path), compress_to_fp16=False)
    if not xml_path.is_file() or not bin_path.is_file():
        raise RuntimeError(f"OpenVINO conversion did not produce {xml_path} and {bin_path}")

    core = ov.Core()
    compiled = core.compile_model(
        str(xml_path), "CPU",
        {"INFERENCE_NUM_THREADS": int(threads), "NUM_STREAMS": 1, "PERFORMANCE_HINT": "LATENCY",
         "INFERENCE_PRECISION_HINT": "f32"}
    )
    ort_out = None
    try:
        import onnxruntime as ort

        so = ort.SessionOptions()
        so.intra_op_num_threads = int(threads)
        so.inter_op_num_threads = 1
        sess = ort.InferenceSession(str(onnx_path), sess_options=so, providers=["CPUExecutionProvider"])
        x = np.random.default_rng(0).random((1, 3, imgsz, imgsz)).astype(np.float32)
        ort_out = sess.run(None, {sess.get_inputs()[0].name: x})[0]
    except Exception:
        x = np.random.default_rng(0).random((1, 3, imgsz, imgsz)).astype(np.float32)

    inp = compiled.input(0)
    out = compiled.output(0)
    request = compiled.create_infer_request()
    y_ov = request.infer({inp: x})[out]
    max_diff = float(np.abs(y_ov.astype(np.float64) - ort_out.astype(np.float64)).max()) if ort_out is not None else None
    expected_out = [1, OUTPUT_CHANNELS, num_anchors(imgsz)]
    errors: list[str] = []
    if list(y_ov.shape) != expected_out:
        errors.append(f"OpenVINO output shape {list(y_ov.shape)} != expected {expected_out}")
    if max_diff is not None and max_diff > 1e-3:
        errors.append(f"OpenVINO vs ONNXRuntime max abs diff {max_diff:.6g} > 1e-3")
    return {
        "errors": errors,
        "files": {"xml": str(xml_path), "bin": str(bin_path)},
        "openvino_version": ov.__version__,
        "input": {"name": inp.get_any_name(), "shape": list(inp.shape), "dtype": str(inp.element_type)},
        "output": {"name": out.get_any_name(), "shape": list(out.shape), "dtype": str(out.element_type)},
        "vs_onnxruntime_max_abs_diff": max_diff,
        "precision": "FP32 (compress_to_fp16=False)",
        "compile_config": {"INFERENCE_NUM_THREADS": int(threads), "NUM_STREAMS": 1, "PERFORMANCE_HINT": "LATENCY",
                           "INFERENCE_PRECISION_HINT": "f32"},
    }


def benchmark_openvino(
    xml_path: str | Path, imgsz: int = TARGET_IMGSZ, threads: int = 2, iters: int = 20, warmup: int = 3
) -> dict[str, Any]:
    """Short CPU latency benchmark of the OpenVINO IR with ``threads`` threads."""
    import openvino as ov

    core = ov.Core()
    compiled = core.compile_model(
        str(xml_path), "CPU",
        {"INFERENCE_NUM_THREADS": int(threads), "NUM_STREAMS": 1, "PERFORMANCE_HINT": "LATENCY",
         "INFERENCE_PRECISION_HINT": "f32"}
    )
    inp = compiled.input(0)
    request = compiled.create_infer_request()
    x = np.random.default_rng(0).random((1, 3, imgsz, imgsz)).astype(np.float32)
    for _ in range(warmup):
        request.infer({inp: x})
    latencies: list[float] = []
    for _ in range(iters):
        t0 = time.perf_counter()
        request.infer({inp: x})
        latencies.append(time.perf_counter() - t0)
    return _benchmark_stats(latencies, threads, warmup) | {"backend": "openvino", "version": ov.__version__}


# ---------------------------------------------------------------------------
# Manifest
# ---------------------------------------------------------------------------
def build_manifest(
    *,
    out_path: Path,
    manifest_path: Path,
    imgsz: int,
    opset: int,
    simplify: bool,
    source: dict[str, Any],
    verification: dict[str, Any],
    openvino: dict[str, Any] | None,
    benchmarks: dict[str, Any] | None,
    compute_sha256: bool,
    max_abs_diff: float,
) -> dict[str, Any]:
    """Assemble the machine-readable contract/manifest JSON."""
    files: dict[str, Any] = {
        "onnx": _file_record(out_path, compute_sha256=compute_sha256),
    }
    source_path = Path(source["path"])
    if source["kind"] == "checkpoint" and source_path.is_file():
        # Input checkpoint can be large; hash it too when SHA-256 is enabled.
        files["pytorch_checkpoint"] = _file_record(source_path, compute_sha256=compute_sha256)
    if openvino is not None:
        files["openvino"] = {
            "xml": _file_record(openvino["files"]["xml"], compute_sha256=compute_sha256),
            "bin": _file_record(openvino["files"]["bin"], compute_sha256=compute_sha256),
        }

    anchors = num_anchors(imgsz)
    counts = anchor_counts(imgsz)
    channel_docs = []
    for idx, name in enumerate(OUTPUT_LAYOUT):
        if idx < 4:
            desc = {
                "cx": f"box centre x in pixels ({imgsz}x{imgsz} letterboxed input)",
                "cy": f"box centre y in pixels ({imgsz}x{imgsz} letterboxed input)",
                "w": "box width in pixels along the angle direction (cos(theta), sin(theta))",
                "h": "box height in pixels perpendicular to the width direction",
            }[name]
            channel_docs.append({"index": idx, "name": name, "kind": "box", "unit": "pixel", "description": desc})
        elif idx < 4 + NUM_CLASSES:
            channel_docs.append(
                {
                    "index": idx,
                    "name": name,
                    "kind": "class_score",
                    "class_id": idx - 4,
                    "activation": "sigmoid",
                    "range": [0.0, 1.0],
                }
            )
        else:
            channel_docs.append(
                {
                    "index": idx,
                    "name": "angle",
                    "kind": "angle",
                    "unit": "radian",
                    "range": [ANGLE_MIN, ANGLE_MAX],
                    "description": "clockwise rotation (image y-down) of the box width axis from +x",
                }
            )

    manifest: dict[str, Any] = {
        "schema_version": 1,
        "format": "yolov8-obb-onnx",
        "model_name": f"mnv3s_obb_{imgsz}",
        "task": "obb",
        "architecture": {
            "backbone": "torchvision MobileNetV3-Small features (taps features.3 / features.8 / features.12 at strides 8/16/32; raw 24/48/576 ch) + 1x1 Conv-BN-SiLU adapters to 64/128/256",
            "neck": "standard YOLOv8-OBB n-scale FPN+PAN (C2f, depth 0.33, width 0.25)",
            "head": "YOLOv8-OBB (nc=4, ne=1 angle, reg_max=16, DFL, one-to-many only, end2end=false)",
            "parameters": None,  # filled by caller when available
            "gflops_960": None,
            "backbone_imagenet_normalization_baked_in": {
                "mean": list(IMAGENET_MEAN),
                "std": list(IMAGENET_STD),
                "note": "Applied inside MNV3SBackbone as buffers; do NOT apply mean/std outside the ONNX/OpenVINO model.",
            },
        },
        "classes": list(CLASS_NAMES),
        "class_order": {i: name for i, name in enumerate(CLASS_NAMES)},
        "num_classes": NUM_CLASSES,
        "input": {
            "name": "images",
            "shape": [1, 3, int(imgsz), int(imgsz)],
            "dtype": "float32",
            "layout": "NCHW",
            "color": "RGB",
            "value_range": [0.0, 1.0],
            "preprocessing": {
                "letterbox": {
                    "target_size": [int(imgsz), int(imgsz)],
                    "keep_aspect_ratio": True,
                    "scaleup": True,
                    "center": True,
                    "pad_value": 114,
                    "stride": max(STRIDES),
                    "interpolation": "bilinear (cv2.INTER_LINEAR)",
                },
                "normalization_external": "divide uint8 RGB by 255.0 only; ImageNet mean/std are inside the model",
                "tensor_layout": "CHW, float32, batch=1, contiguous",
                "reference": "matches Ultralytics predictor/preprocess: BGR frame -> RGB -> letterbox(114) -> /255 -> NCHW",
            },
        },
        "output": {
            "name": "output0",
            "shape": [1, OUTPUT_CHANNELS, anchors],
            "dtype": "float32",
            "layout": "channels-first [batch, 4 + nc + 1, anchors]",
            "channel_count": OUTPUT_CHANNELS,
            "channel_count_formula": "4 (box xywh) + nc (4 class scores) + 1 (angle) = 9",
            "channels": channel_docs,
            "box_format": {
                "representation": "decoded rotated box, center-based xywh + angle (no objectness score)",
                "units": f"pixels in the {imgsz}x{imgsz} letterboxed input",
                "angle": {
                    "channel": 4 + NUM_CLASSES,
                    "unit": "radian",
                    "range": [ANGLE_MIN, ANGLE_MAX],
                    "range_text": "[-pi/4, 3pi/4) = [-0.785398, 2.356194) rad",
                    "convention": "width axis direction = (cos(theta), sin(theta)); +theta rotates clockwise on screen because image y points down; h axis is perpendicular",
                    "corner_formula": "c0=(+w/2,+h/2), c1=(+w/2,-h/2), c2=(-w/2,-h/2), c3=(-w/2,+h/2) rotated by theta: c_i = (cx,cy) + s_w*(w/2)*(cos t,sin t) + s_h*(h/2)*(-sin t,cos t)",
                    "opencv_equivalent": "cv::RotatedRect(cv::Point2f(cx, cy), cv::Size2f(w, h), theta * 180 / CV_PI); cv::boxPoints() gives the same corners",
                },
            },
            "class_scores": {
                "channels": list(range(4, 4 + NUM_CLASSES)),
                "order": list(CLASS_NAMES),
                "activation": "sigmoid (already applied in the exported graph)",
                "range": [0.0, 1.0],
                "objectness": "none (YOLOv8 head: class score is the confidence)",
            },
            "anchors": anchors,
            "anchor_layout": {
                "strides": list(STRIDES),
                "counts": {str(k): v for k, v in counts.items()},
                "order": "concatenated by stride: stride-8 grid (row-major) then stride-16 then stride-32; anchor centres at (gx+0.5, gy+0.5)*stride",
            },
            "nms_embedded": False,
            "postprocess": "external rotated-box NMS required; threshold class scores (already sigmoid), pick best class per anchor, convert xywh+angle to corners, NMS (e.g. rotated IoU), then map boxes back to the original image",
            "map_back_to_original": "gain=min(imgsz/w0, imgsz/h0); x_orig=(cx - pad_x)/gain; y_orig=(cy - pad_y)/gain; w_orig=w/gain; h_orig=h/gain; pad_x=(imgsz - w0*gain)/2; pad_y=(imgsz - h0*gain)/2; theta unchanged",
            "decode_hint": "Model outputs are already decoded (DFL + dist2rbox + strides applied). No DFL/prob decoding is needed in C++; only score thresholding + rotated NMS + letterbox unscaling.",
        },
        "export": {
            "format": "onnx",
            "opset": int(opset),
            "batch": 1,
            "dynamic": False,
            "simplify": bool(simplify),
            "nms": False,
            "imgsz": int(imgsz),
            "precision": "FP32",
            "input_layout": "NCHW",
            "output_layout": "channels-first",
        },
        "files": files,
        "source": {
            "path": source["path"],
            "kind": source["kind"],
            "random_init": bool(source["random_init"]),
            "sha256": files.get("pytorch_checkpoint", {}).get("sha256") if compute_sha256 else None,
        },
        "verification": verification,
        "openvino": openvino,
        "benchmarks": benchmarks,
        "versions": _version_dict(),
        "created_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "notes": [
            "Class order is fixed across dataset, checkpoint, ONNX metadata and manifest: blue_small, blue_big, red_small, red_big.",
            "Channel 8 is the angle; there is no objectness channel. Output is raw (no NMS/top-k).",
            "External preprocessing must NOT apply ImageNet mean/std: MobileNetV3-Small ImageNet normalization is baked into the graph.",
            "Model was trained off-NUC and is intended for OpenVINO deployment on the NUC; the C++ profile uses 768x768, so export with --imgsz 768 for deployment.",
        ],
    }
    return manifest


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Export MNV3S YOLOv8-OBB to fixed-shape ONNX (opset 12, default 960x960; NUC profile uses 768x768) + manifest.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--model", required=True, help="trained .pt checkpoint or model .yaml (random weights for structural export)")
    parser.add_argument("--out", default="exports/mnv3s_obb_960.onnx", help="output ONNX path (input size follows --imgsz)")
    parser.add_argument("--manifest", default=None, help="manifest JSON path (default: <out stem>.manifest.json)")
    parser.add_argument("--imgsz", type=int, default=TARGET_IMGSZ, help="square input size (kit default 960; NUC deployment profile uses 768)")
    parser.add_argument("--opset", type=int, default=12, help="ONNX opset (contract: 12)")
    parser.add_argument("--simplify", action=argparse.BooleanOptionalAction, default=True, help="run onnxslim simplification")
    parser.add_argument("--openvino", action="store_true", help="also convert ONNX to FP32 OpenVINO IR (.xml/.bin)")
    parser.add_argument("--openvino-xml", default=None, help="OpenVINO XML path (default: <out stem>_openvino.xml)")
    parser.add_argument("--benchmark", action="store_true", help="run short CPU latency benchmark (ONNX Runtime, and OpenVINO if --openvino)")
    parser.add_argument("--threads", type=int, default=2, help="CPU intra-op / inference threads for verify + benchmark")
    parser.add_argument("--bench-iters", type=int, default=20, help="measured benchmark iterations")
    parser.add_argument("--bench-warmup", type=int, default=3, help="benchmark warmup iterations")
    parser.add_argument("--max-abs-diff", type=float, default=0.02, help="max allowed |ONNX - PyTorch| on the reference input")
    parser.add_argument("--seed", type=int, default=0, help="seed for the deterministic reference input")
    parser.add_argument("--no-sha256", action="store_true", help="skip SHA-256 hashing of output/source files in the manifest")
    parser.add_argument("--skip-verify", action="store_true", help="skip onnxruntime numeric/shape verification (manifest will say so)")
    parser.add_argument("--strict-names", action=argparse.BooleanOptionalAction, default=True, help="reject checkpoints with non-canonical class names")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if args.imgsz != TARGET_IMGSZ:
        print(f"NOTE: --imgsz {args.imgsz} != kit default {TARGET_IMGSZ}. The NUC deployment profile uses 768; keep C++ config input_size in sync.")
    if args.opset != 12:
        print(f"WARNING: --opset {args.opset} != 12; deployment contract is opset 12.")
    if not args.openvino and args.openvino_xml:
        parser.error("--openvino-xml requires --openvino")

    out_path = Path(args.out).expanduser().resolve()
    manifest_path = Path(args.manifest).expanduser().resolve() if args.manifest else out_path.with_suffix(".manifest.json")
    compute_sha256 = not args.no_sha256

    print(f"[export] model    : {Path(args.model).expanduser().resolve()}")
    print(f"[export] onnx out : {out_path}")
    print(f"[export] manifest : {manifest_path}")
    print(f"[export] config   : imgsz={args.imgsz}, opset={args.opset}, batch=1, dynamic=False, nms=None, opset-12, simplify={args.simplify}")

    model, source = load_model(args.model, strict_names=args.strict_names)
    if source["random_init"]:
        print("[export] NOTE: exporting from YAML -> random weights; output is structural only, not a trained detector.")
    head = model.model[-1]
    params = int(sum(p.numel() for p in model.parameters()))
    gflops = None
    try:
        from ultralytics.utils.torch_utils import get_flops

        gflops = float(get_flops(model, imgsz=args.imgsz))
    except Exception as exc:  # thop missing or profiling issue: not fatal
        print(f"[export] WARNING: could not measure GFLOPs: {exc}")
    gflops_text = f"{gflops:.2f}" if gflops else "n/a"
    print(
        f"[export] model built: params={params:,}, nc={head.nc}, stride={model.stride.tolist()}, "
        f"gflops@{args.imgsz}={gflops_text}, names={list(model.names.values())}"
    )

    # PyTorch reference before export (same export-mode output layout as ONNX).
    x_torch, y_torch = pytorch_reference_forward(model, args.imgsz, seed=args.seed)
    print(f"[export] PyTorch reference output: {tuple(y_torch.shape)} (channels={OUTPUT_CHANNELS}, anchors={num_anchors(args.imgsz)})")

    onnx_path = export_onnx(model, out_path, imgsz=args.imgsz, opset=args.opset, simplify=args.simplify)
    print(f"[export] ONNX written: {onnx_path} ({Path(onnx_path).stat().st_size / 1e6:.2f} MB)")

    verification: dict[str, Any] = {"performed": False}
    if not args.skip_verify:
        verification = verify_onnx(
            onnx_path,
            x_torch,
            y_torch,
            imgsz=args.imgsz,
            max_abs_diff=args.max_abs_diff,
            threads=args.threads,
        )
        verification["performed"] = True
        v = verification["onnxruntime"]
        print(
            f"[export] ONNX verified: input={v['input_names']} {v['input_shapes']} -> "
            f"output={v['output_names']} {v['output_shapes']}; "
            f"max|ONNX-PyTorch|={verification['numeric']['pytorch_vs_onnx_max_abs_diff']:.3g}"
        )
        stats = verification["output_stats"]
        print(
            f"[export] output layout: ch0-3 xywh px; ch4-7 class sigmoid "
            f"[{stats['class_score_min']:.4g}, {stats['class_score_max']:.4g}]; "
            f"ch8 angle rad [{stats['angle_min']:.4f}, {stats['angle_max']:.4f}]"
        )
        if verification["errors"]:
            for err in verification["errors"]:
                print(f"ERROR: {err}", file=sys.stderr)
            raise SystemExit(1)

    openvino: dict[str, Any] | None = None
    if args.openvino:
        xml_path = (
            Path(args.openvino_xml).expanduser().resolve()
            if args.openvino_xml
            else out_path.with_name(f"{out_path.stem}_openvino.xml")
        )
        print(f"[export] converting ONNX -> OpenVINO IR: {xml_path}")
        openvino = convert_to_openvino(onnx_path, xml_path, imgsz=args.imgsz, threads=args.threads)
        print(
            f"[export] OpenVINO: input={openvino['input']['name']} {openvino['input']['shape']} -> "
            f"output={openvino['output']['name']} {openvino['output']['shape']}; "
            f"max|OV-ORT|={openvino['vs_onnxruntime_max_abs_diff']}"
        )
        if openvino["errors"]:
            for err in openvino["errors"]:
                print(f"ERROR: {err}", file=sys.stderr)
            raise SystemExit(1)

    benchmarks: dict[str, Any] | None = None
    if args.benchmark:
        benchmarks = {
            "onnxruntime": benchmark_onnxruntime(
                onnx_path, imgsz=args.imgsz, threads=args.threads, iters=args.bench_iters, warmup=args.bench_warmup
            )
        }
        print(
            f"[bench] ONNX Runtime CPU ({args.threads} threads, {args.bench_iters} runs): "
            f"mean={benchmarks['onnxruntime']['mean_ms']:.1f} ms, median={benchmarks['onnxruntime']['median_ms']:.1f} ms"
        )
        if openvino is not None:
            benchmarks["openvino"] = benchmark_openvino(
                openvino["files"]["xml"], imgsz=args.imgsz, threads=args.threads, iters=args.bench_iters, warmup=args.bench_warmup
            )
            print(
                f"[bench] OpenVINO CPU ({args.threads} threads, {args.bench_iters} runs): "
                f"mean={benchmarks['openvino']['mean_ms']:.1f} ms, median={benchmarks['openvino']['median_ms']:.1f} ms"
            )

    manifest = build_manifest(
        out_path=out_path,
        manifest_path=manifest_path,
        imgsz=args.imgsz,
        opset=args.opset,
        simplify=args.simplify,
        source=source,
        verification=verification,
        openvino=openvino,
        benchmarks=benchmarks,
        compute_sha256=compute_sha256,
        max_abs_diff=args.max_abs_diff,
    )
    manifest["architecture"]["parameters"] = params
    manifest["architecture"]["gflops_960"] = round(gflops, 2) if gflops else None
    manifest["architecture"]["gflops_note"] = (
        f"THOP profile at {args.imgsz}x{args.imgsz} on the unfused model (Ultralytics get_flops)" if gflops else "not available"
    )
    manifest_path.parent.mkdir(parents=True, exist_ok=True)
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"[export] manifest written: {manifest_path}")
    if compute_sha256:
        print(f"[export] onnx sha256: {manifest['files']['onnx']['sha256']}")
    print("[export] OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
