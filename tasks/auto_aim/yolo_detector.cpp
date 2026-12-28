#include "tasks/auto_aim/yolo_detector.hpp"

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <list>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "tasks/auto_aim/detector.hpp"
#include "tasks/auto_aim/yolo_obb.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

#ifdef YC_WITH_OPENVINO
#include <openvino/openvino.hpp>
#endif

namespace auto_aim
{
namespace
{
#ifdef YC_WITH_OPENVINO
std::string join_names(const std::vector<std::string> & names)
{
  std::string result;
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (i > 0) result += ",";
    result += names[i];
  }
  return result;
}

std::vector<int> read_input_size(const tools::Yaml & yolo)
{
  const auto input_size = yolo["input_size"];
  if (input_size.is_null()) {
    throw std::runtime_error("detector.backend=yolo 需要在 detector.yolo.input_size 设置输入尺寸");
  }

  std::vector<int> size;
  if (input_size.type() == tools::Yaml::Type::sequence) {
    size = input_size.as<std::vector<int>>();
  } else {
    const int side = input_size.as<int>();
    size = {side, side};
  }
  if (size.size() != 2) {
    throw std::runtime_error("detector.yolo.input_size 必须是单个整数或 [width, height]");
  }
  if (size[0] <= 0 || size[1] <= 0 || size[0] % 32 != 0 || size[1] % 32 != 0) {
    throw std::runtime_error("detector.yolo.input_size 必须为正数且能被 32 整除");
  }
  return size;
}

std::uint64_t fnv1a64_update(std::uint64_t hash, const char * data, std::size_t size)
{
  for (std::size_t i = 0; i < size; ++i) {
    hash ^= static_cast<unsigned char>(data[i]);
    hash *= 1099511628211ULL;
  }
  return hash;
}

std::uint64_t model_fingerprint(const std::filesystem::path & xml_path)
{
  std::uint64_t hash = 14695981039346656037ULL;
  std::vector<std::filesystem::path> files{xml_path};
  if (xml_path.extension() == ".xml") {
    auto bin_path = xml_path;
    bin_path.replace_extension(".bin");
    if (std::filesystem::exists(bin_path)) files.push_back(bin_path);
  }

  for (const auto & path : files) {
    std::ifstream file(path, std::ios::binary);
    if (!file) continue;
    char buffer[1 << 15];
    while (file) {
      file.read(buffer, sizeof(buffer));
      const auto count = file.gcount();
      if (count > 0) hash = fnv1a64_update(hash, buffer, static_cast<std::size_t>(count));
    }
  }
  return hash;
}

std::string hex64(std::uint64_t value)
{
  std::ostringstream stream;
  stream << std::hex << std::setfill('0') << std::setw(16) << value;
  return stream.str();
}
#endif
}  // namespace

#ifdef YC_WITH_OPENVINO

struct YoloObbDetector::Impl
{
  Impl(const std::string & config_path)
  {
    const auto yaml = tools::load(config_path);
    const auto yolo = yaml["detector"]["yolo"];
    if (yolo.is_null()) {
      throw std::runtime_error(
        "detector.backend=yolo 需要 detector.yolo 配置段（model/input_size/classes 等）");
    }

    const std::string model_config_path = tools::read<std::string>(yolo, "model", "");
    if (model_config_path.empty()) {
      throw std::runtime_error("detector.yolo.model 不能为空");
    }

    const auto input_size = read_input_size(yolo);
    input_width = input_size[0];
    input_height = input_size[1];

    class_names =
      tools::read<std::vector<std::string>>(yolo, "classes", {"blue_small", "blue_big",
                                                              "red_small", "red_big"});
    classes = parse_yolo_obb_classes(class_names);
    class_count = static_cast<int>(classes.size());

    score_threshold = static_cast<float>(tools::read<double>(yolo, "score_threshold", 0.25));
    nms_iou = static_cast<float>(tools::read<double>(yolo, "nms_iou", 0.45));
    max_detections = tools::read<int>(yolo, "max_detections", 30);
    num_threads = tools::read<int>(yolo, "threads", 2);
    device = tools::read<std::string>(yolo, "device", "CPU");
    imagenet_normalize = tools::read<bool>(yolo, "imagenet_normalize", false);

    if (!(score_threshold >= 0.0f && score_threshold < 1.0f)) {
      throw std::runtime_error("detector.yolo.score_threshold 必须在 [0, 1) 内");
    }
    if (!(nms_iou > 0.0f && nms_iou < 1.0f)) {
      throw std::runtime_error("detector.yolo.nms_iou 必须在 (0, 1) 内");
    }
    if (max_detections <= 0) {
      throw std::runtime_error("detector.yolo.max_detections 必须为正数");
    }
    if (num_threads <= 0) {
      throw std::runtime_error("detector.yolo.threads 必须为正数");
    }
    if (device.empty()) device = "CPU";

    model_path = std::filesystem::absolute(model_config_path).lexically_normal();
    if (!std::filesystem::exists(model_path)) {
      throw std::runtime_error("YOLO 模型文件不存在：" + model_path.string());
    }

    std::shared_ptr<ov::Model> model;
    try {
      model = core.read_model(model_path.string());
    } catch (const std::exception & e) {
      throw std::runtime_error("加载 YOLO 模型失败（" + model_path.string() + "）：" + e.what());
    }

    if (model->inputs().size() != 1) {
      throw std::runtime_error("YOLO 模型必须只有 1 个输入");
    }
    if (model->outputs().size() != 1) {
      throw std::runtime_error("YOLO 模型必须只有 1 个输出");
    }

    const auto input_port = model->input(0);
    const auto input_pshape = input_port.get_partial_shape();
    if (!input_pshape.is_static()) {
      throw std::runtime_error("YOLO 模型的输入 shape 必须是静态的");
    }
    if (input_port.get_element_type() != ov::element::f32) {
      throw std::runtime_error("YOLO 模型的输入必须是 float32");
    }
    input_shape = input_pshape.to_shape();
    if (input_shape.size() != 4 || input_shape[0] != 1 || input_shape[1] != 3 ||
        input_shape[2] != static_cast<std::size_t>(input_height) ||
        input_shape[3] != static_cast<std::size_t>(input_width)) {
      std::ostringstream message;
      message << "YOLO 模型输入 shape 与配置不匹配，模型为 [";
      for (std::size_t i = 0; i < input_shape.size(); ++i) {
        if (i > 0) message << ",";
        message << input_shape[i];
      }
      message << "]，配置为 [1,3," << input_height << "," << input_width << "]";
      throw std::runtime_error(message.str());
    }

    const auto output_port = model->output(0);
    const auto output_pshape = output_port.get_partial_shape();
    if (!output_pshape.is_static()) {
      throw std::runtime_error("YOLO 模型的输出 shape 必须是静态的");
    }
    if (output_port.get_element_type() != ov::element::f32) {
      throw std::runtime_error("YOLO 模型的输出必须是 float32");
    }
    output_shape = output_pshape.to_shape();
    if (output_shape.size() != 3 || output_shape[0] != 1 ||
        output_shape[1] != static_cast<std::size_t>(4 + class_count + 1) || output_shape[2] == 0) {
      std::ostringstream message;
      message << "YOLO 模型输出 shape 必须是 [1,4+nc+1,N]，nc=" << class_count << "，实际为 [";
      for (std::size_t i = 0; i < output_shape.size(); ++i) {
        if (i > 0) message << ",";
        message << output_shape[i];
      }
      message << "]";
      throw std::runtime_error(message.str());
    }

    try {
      compiled_model = core.compile_model(
        model, device, ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY),
        ov::inference_num_threads(num_threads));
    } catch (const std::exception & e) {
      throw std::runtime_error("编译 YOLO 模型失败（device=" + device + "）：" + e.what());
    }

    request = compiled_model.create_infer_request();
    input_tensor = ov::Tensor(ov::element::f32, input_shape);

    tools::logger()->info(
      "[YoloObbDetector] model='{}' input={}x{} output=1x{}x{} classes={} ({}) "
      "score_threshold={:.3f} nms_iou={:.2f} max_detections={} device={} threads={} "
      "imagenet_normalize={} fnv1a64={}",
      model_path.string(), input_width, input_height, output_shape[1], output_shape[2],
      class_count, join_names(class_names), score_threshold, nms_iou, max_detections, device,
      num_threads, imagenet_normalize ? "true" : "false", hex64(model_fingerprint(model_path)));
  }

  int input_width = 0;
  int input_height = 0;
  int class_count = 0;
  float score_threshold = 0.25f;
  float nms_iou = 0.45f;
  int max_detections = 30;
  int num_threads = 2;
  std::string device;
  bool imagenet_normalize = false;

  std::vector<std::string> class_names;
  std::vector<YoloObbClass> classes;
  std::filesystem::path model_path;

  ov::Core core;
  ov::CompiledModel compiled_model;
  ov::InferRequest request;
  ov::Tensor input_tensor;
  ov::Shape input_shape;
  ov::Shape output_shape;
};

YoloObbDetector::YoloObbDetector(const std::string & config_path)
: impl_(std::make_unique<Impl>(config_path))
{
}

YoloObbDetector::~YoloObbDetector() = default;

std::list<Armor> YoloObbDetector::detect(const cv::Mat & bgr_img, DetectionDebug * debug)
{
  if (debug != nullptr) *debug = DetectionDebug{};
  if (bgr_img.empty()) return {};

  const auto input =
    prepare_yolo_obb_input(bgr_img, impl_->input_width, impl_->input_height,
                           impl_->input_tensor.data<float>(), impl_->imagenet_normalize);
  impl_->request.set_input_tensor(impl_->input_tensor);
  impl_->request.infer();

  const auto output = impl_->request.get_output_tensor(0);
  const auto output_shape = output.get_shape();
  if (output_shape.size() != 3) {
    throw std::runtime_error("YOLO 推理输出 shape 异常");
  }

  auto candidates = decode_yolo_obb(
    static_cast<const float *>(output.data()), output_shape[1], output_shape[2],
    impl_->class_count, impl_->score_threshold);
  candidates =
    nms_yolo_obb(std::move(candidates), impl_->nms_iou, impl_->max_detections);
  auto armors = yolo_obb_to_armors(
    candidates, impl_->classes, input.scale, input.pad_x, input.pad_y);

  if (debug != nullptr) {
    debug->candidate_armors.assign(armors.begin(), armors.end());
  }
  return armors;
}

std::string YoloObbDetector::name() const { return "yolo"; }

#else

struct YoloObbDetector::Impl
{
};

YoloObbDetector::YoloObbDetector(const std::string &)
{
  throw std::runtime_error(
    "detector.backend=yolo 需要以 -DYC_WITH_OPENVINO=ON 构建，并让 CMake 找到 OpenVINO");
}

YoloObbDetector::~YoloObbDetector() = default;

std::list<Armor> YoloObbDetector::detect(const cv::Mat &, DetectionDebug *) { return {}; }

std::string YoloObbDetector::name() const { return "yolo"; }

#endif

}  // namespace auto_aim
