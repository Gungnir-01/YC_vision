// tests/hybrid_roi_probe.cpp — 整车 ROI / 灯条分簇 / 装甲精修离线探针
//
// 目的：在不新增整车检测模型的前提下，比较“全帧传统识别”与几种整车框/ROI 来源：
//   global          全帧传统基线
//   oracle_vehicle  人工标注整车框（M4 上界 / 用于隔离 ROI 收益）
//   tracker_roi     由 11D 跟踪器状态投影出的整车 ROI（M2）
//   bar_cluster     全局灯条检测 → 按距离/尺度分簇 → 每簇 ROI 内传统配对（M1）
//
// 所有模式复用 TraditionalDetector（detect_lightbars/pair_lightbars）、Solver、Tracker；
// 输出逐帧 JSONL 与汇总 JSON，供离线报告使用。
//
// 用法：
//   ./build/hybrid_roi_probe <config> <video> <annotations.jsonl> <mode> <out_prefix>
//        [max_frames=300] [--rotate-180] [--fixed-fps=40]
//        [--eps-k=2.6] [--margin-k=0.9] [--min-margin-px=20] [--min-bars=2]
//        [--mark-reflections=1] [--tracker-xy-margin=0.25] [--tracker-z-half=0.22]
//
// annotations JSONL 每行：
//   {"vehicle_boxes":[[x1,y1,x2,y2],...],
//    "armor_boxes":[[x1,y1,x2,y2],...],
//    "armor_vehicle":[0,0,...],
//    "reflection_boxes":[[x1,y1,x2,y2],...]}
// 坐标为正立图像的像素坐标（与视频帧一致）。

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "tasks/auto_aim/projection.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/traditional_detector.hpp"
#include "tasks/auto_aim/transform.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/runtime.hpp"
#include "tools/yaml.hpp"

namespace
{
struct Box
{
  float x1 = 0, y1 = 0, x2 = 0, y2 = 0;
};
using Boxes = std::vector<Box>;

struct FrameAnn
{
  Boxes vehicle_boxes;
  Boxes armor_boxes;
  std::vector<int> armor_vehicle;
  Boxes reflection_boxes;
  bool valid = false;
};

struct Frag
{
  int frame = 0;
  std::string mode;
  Boxes rois;
  Boxes gt_vehicle_boxes;
  Boxes gt_armor_boxes;
  Boxes gt_reflection_boxes;
  std::vector<int> gt_armor_vehicle;
  std::vector<cv::Point2f> det_centers;
  std::vector<cv::Point2f> det_bar_l;
  std::vector<cv::Point2f> det_bar_r;
  std::vector<double> det_ratio, det_wpx, det_z, det_dist, det_reproj;
  std::vector<int> det_cls;  // 0=tp 1=reflection 2=cross_target 3=other
  int selected_id = -1;
  std::string tracker_state = "lost";
  int selected_cls = -1;
  double selected_ratio = 0, selected_wpx = 0, selected_z = 0, selected_dist = 0;
  bool fallback_global = false;
  int gt_armor_matched = 0;
  int gt_armor_total = 0;
  int det_reflection = 0, det_cross = 0, det_tp = 0, det_other = 0;
  double roi_area_ratio = 0;
};

std::vector<FrameAnn> load_annotations(const std::string & path)
{
  std::vector<FrameAnn> out;
  std::ifstream f(path);
  if (!f) throw std::runtime_error("无法打开标注文件: " + path);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty()) continue;
    FrameAnn a;
    // 极简 JSON 解析：按字段提取数字数组，避免为探针引入额外依赖。
    auto read_boxes = [&](const std::string & key, Boxes & boxes) {
      auto p = line.find("\"" + key + "\"");
      if (p == std::string::npos) return;
      auto lb = line.find('[', p);
      if (lb == std::string::npos) return;
      // 找匹配的 "]"（数组内只有 [ ]）
      int depth = 0;
      std::size_t i = lb;
      for (; i < line.size(); ++i) {
        if (line[i] == '[') ++depth;
        else if (line[i] == ']') {
          --depth;
          if (depth == 0) break;
        }
      }
      std::string sub = line.substr(lb, i - lb + 1);
      std::stringstream ss(sub);
      std::string tok;
      std::vector<float> vals;
      while (std::getline(ss, tok, ',')) {
        std::string t;
        for (char c : tok)
          if ((c >= '0' && c <= '9') || c == '.' || c == '-') t.push_back(c);
        if (!t.empty()) {
          try {
            vals.push_back(std::stof(t));
          } catch (...) {
          }
        }
      }
      for (std::size_t k = 0; k + 3 < vals.size(); k += 4) {
        boxes.push_back({vals[k], vals[k + 1], vals[k + 2], vals[k + 3]});
      }
    };
    read_boxes("vehicle_boxes", a.vehicle_boxes);
    read_boxes("armor_boxes", a.armor_boxes);
    read_boxes("reflection_boxes", a.reflection_boxes);
    // armor_vehicle: [0,0,1,...]
    {
      auto p = line.find("\"armor_vehicle\"");
      if (p != std::string::npos) {
        auto lb = line.find('[', p);
        auto rb = line.find(']', lb);
        if (lb != std::string::npos && rb != std::string::npos) {
          std::stringstream ss(line.substr(lb + 1, rb - lb - 1));
          std::string tok;
          while (std::getline(ss, tok, ',')) {
            try {
              a.armor_vehicle.push_back(std::stoi(tok));
            } catch (...) {
            }
          }
        }
      }
    }
    a.valid = true;
    out.push_back(std::move(a));
  }
  return out;
}

// 与 detectors 无关的纯几何工具 -------------------------------------------------
struct Cluster
{
  std::vector<int> idx;
  double med_len = 0.0;
  double center_y = 0.0;
  Box box;  // 灯条端点外接框（像素）
  bool reflection = false;
};

double overlap_ratio(float a1, float a2, float b1, float b2)
{
  float inter = std::min(a2, b2) - std::max(a1, b1);
  if (inter <= 0) return 0.0;
  float w = std::min(a2 - a1, b2 - b1);
  return w > 1e-3f ? static_cast<double>(inter / w) : 0.0;
}

Box expand_box(const Box & b, float margin, int w, int h)
{
  Box o;
  o.x1 = std::max(0.0f, b.x1 - margin);
  o.y1 = std::max(0.0f, b.y1 - margin);
  o.x2 = std::min(static_cast<float>(w - 1), b.x2 + margin);
  o.y2 = std::min(static_cast<float>(h - 1), b.y2 + margin);
  return o;
}

Box box_from_points(const std::vector<cv::Point2f> & pts)
{
  Box b;
  b.x1 = b.y1 = std::numeric_limits<float>::max();
  b.x2 = b.y2 = std::numeric_limits<float>::lowest();
  for (const auto & p : pts) {
    b.x1 = std::min(b.x1, p.x);
    b.y1 = std::min(b.y1, p.y);
    b.x2 = std::max(b.x2, p.x);
    b.y2 = std::max(b.y2, p.y);
  }
  return b;
}

bool box_contains(const Box & b, const cv::Point2f & p, float expand = 0)
{
  return p.x >= b.x1 - expand && p.x <= b.x2 + expand && p.y >= b.y1 - expand &&
         p.y <= b.y2 + expand;
}

bool box_contains_box(const Box & b, const Box & inner, float expand = 0)
{
  return inner.x1 >= b.x1 - expand && inner.x2 <= b.x2 + expand &&
         inner.y1 >= b.y1 - expand && inner.y2 <= b.y2 + expand;
}

float box_iou(const Box & a, const Box & b)
{
  float ix1 = std::max(a.x1, b.x1), iy1 = std::max(a.y1, b.y1);
  float ix2 = std::min(a.x2, b.x2), iy2 = std::min(a.y2, b.y2);
  float iw = std::max(0.0f, ix2 - ix1), ih = std::max(0.0f, iy2 - iy1);
  float inter = iw * ih;
  float ua = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter;
  return ua > 1e-3f ? inter / ua : 0.0f;
}

double median(std::vector<double> v)
{
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

std::vector<Cluster> cluster_bars(
  const std::list<auto_aim::Lightbar> & bars, double eps_k, int min_bars)
{
  std::vector<const auto_aim::Lightbar *> bs;
  std::vector<double> lens;
  for (const auto & b : bars) {
    bs.push_back(&b);
    lens.push_back(b.length);
  }
  std::vector<Cluster> out;
  if (bs.size() < static_cast<std::size_t>(std::max(1, min_bars))) return out;
  const double med = median(lens);
  const double eps = eps_k * med;
  const int n = static_cast<int>(bs.size());
  std::vector<int> parent(n);
  for (int i = 0; i < n; ++i) parent[i] = i;
  std::function<int(int)> find = [&](int x) {
    return parent[x] == x ? x : parent[x] = find(parent[x]);
  };
  auto unite = [&](int a, int b) {
    a = find(a);
    b = find(b);
    if (a != b) parent[a] = b;
  };
  for (int i = 0; i < n; ++i) {
    for (int j = i + 1; j < n; ++j) {
      if (cv::norm(bs[i]->center - bs[j]->center) <= eps) unite(i, j);
    }
  }
  std::map<int, std::vector<int>> groups;
  for (int i = 0; i < n; ++i) groups[find(i)].push_back(i);
  for (auto & kv : groups) {
    auto & ids = kv.second;
    if (static_cast<int>(ids.size()) < min_bars) continue;
    Cluster c;
    c.idx = ids;
    std::vector<double> cl, cy;
    std::vector<cv::Point2f> pts;
    for (int id : ids) {
      cl.push_back(bs[id]->length);
      cy.push_back(bs[id]->center.y);
      pts.push_back(bs[id]->center);
      pts.push_back(bs[id]->top);
      pts.push_back(bs[id]->bottom);
    }
    c.med_len = median(cl);
    c.center_y = median(cy);
    c.box = box_from_points(pts);
    out.push_back(std::move(c));
  }
  // 反光簇标记：位于其上方、水平重叠、灯条中位长度明显更短（反光更远/更小）。
  for (std::size_t i = 0; i < out.size(); ++i) {
    for (std::size_t j = 0; j < out.size(); ++j) {
      if (i == j) continue;
      if (out[i].center_y >= out[j].center_y) continue;  // i 必须在上方
      if (overlap_ratio(out[i].box.x1, out[i].box.x2, out[j].box.x1, out[j].box.x2) < 0.5)
        continue;
      if (out[i].med_len >= 1.08 * out[j].med_len) out[j].reflection = true;
    }
  }
  return out;
}

std::vector<Box> cluster_rois(
  const std::list<auto_aim::Lightbar> & bars, double eps_k, double margin_k,
  float min_margin_px, int min_bars, bool mark_reflections, int w, int h, int max_rois,
  bool * fallback)
{
  auto clusters = cluster_bars(bars, eps_k, min_bars);
  std::vector<Box> rois;
  for (const auto & c : clusters) {
    if (mark_reflections && c.reflection) continue;
    float margin = std::max(min_margin_px, static_cast<float>(margin_k * c.med_len));
    Box r = expand_box(c.box, margin, w, h);
    if (r.x2 - r.x1 < 8 || r.y2 - r.y1 < 8) continue;
    rois.push_back(r);
  }
  std::sort(rois.begin(), rois.end(), [](const Box & a, const Box & b) { return a.x1 < b.x1; });
  if (static_cast<int>(rois.size()) > max_rois) rois.resize(max_rois);
  if (rois.empty() && fallback) *fallback = true;
  return rois;
}

// ROI 投影（M2）：用跟踪器上一帧的车辆状态投影 3D 车体 AABB。
std::vector<Box> tracker_rois(
  const auto_aim::Tracker & tracker, const auto_aim::Projection & projection,
  double xy_margin, double z_half, float px_margin, int w, int h, int max_rois)
{
  std::vector<Box> rois;
  for (const auto & t : tracker.tracks()) {
    if (t.state == "tentative" || !t.vehicle) continue;
    if (cv::norm(t.vehicle_center) < 1e-6) continue;
    double r = t.vehicle_radius > 0.05 ? t.vehicle_radius : 0.18;
    double hx = r + xy_margin;
    double hy = r + xy_margin;
    double hz = z_half;
    std::vector<cv::Vec3d> pts;
    for (int sx : {-1, 1})
      for (int sy : {-1, 1})
        for (int sz : {-1, 1})
          pts.emplace_back(
            t.vehicle_center[0] + sx * hx, t.vehicle_center[1] + sy * hy,
            t.vehicle_center[2] + sz * hz);
    for (const auto & ac : t.armor_centers) pts.push_back(ac);
    std::vector<cv::Point2f> px;
    for (const auto & p : pts) {
      const auto q = projection.project_world(p);
      if (q.in_front && std::isfinite(q.px.x) && std::isfinite(q.px.y)) px.push_back(q.px);
    }
    if (px.size() < 2) continue;
    Box b = expand_box(box_from_points(px), px_margin, w, h);
    if (b.x2 - b.x1 < 16 || b.y2 - b.y1 < 16) continue;
    rois.push_back(b);
  }
  std::sort(rois.begin(), rois.end(), [](const Box & a, const Box & b) { return a.x1 < b.x1; });
  if (static_cast<int>(rois.size()) > max_rois) rois.resize(max_rois);
  return rois;
}

void offset_armor(auto_aim::Armor & a, float dx, float dy)
{
  auto off = [&](cv::Point2f & p) {
    p.x += dx;
    p.y += dy;
  };
  off(a.center);
  for (auto & p : a.points) off(p);
  for (auto * lb : {&a.left, &a.right}) {
    off(lb->center);
    off(lb->top);
    off(lb->bottom);
    for (auto & p : lb->points) off(p);
    lb->rotated_rect.center.x += dx;
    lb->rotated_rect.center.y += dy;
  }
}

struct ArmorJson
{
  cv::Point2f center, bar_l, bar_r;
  double ratio = 0, wpx = 0, z = 0, dist = 0, reproj = 0;
  bool solved = false;
  int cls = 3;
};

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 6) {
    std::printf(
      "用法: %s <config> <video> <annotations.jsonl> <mode:global|oracle_vehicle|tracker_roi|"
      "bar_cluster> <out_prefix> [max_frames=300] [--rotate-180] [--fixed-fps=40] "
      "[--eps-k=2.6] [--margin-k=0.9] [--min-margin-px=20] [--min-bars=2] "
      "[--mark-reflections=1] [--tracker-xy-margin=0.25] [--tracker-z-half=0.22]\n",
      argv[0]);
    return 1;
  }
  const std::string config_path = argv[1];
  const std::string video_path = argv[2];
  const std::string ann_path = argv[3];
  const std::string mode = argv[4];
  const std::string out_prefix = argv[5];
  int max_frames = 300;
  bool rotate_180 = false;
  double fixed_fps = 40.0;
  double eps_k = 2.6;
  double margin_k = 0.9;
  float min_margin_px = 20.0f;
  int min_bars = 2;
  bool mark_reflections = true;
  double tracker_xy_margin = 0.25;
  double tracker_z_half = 0.22;
  for (int i = 6; i < argc; ++i) {
    const std::string a = argv[i];
    auto val = [&](const std::string & prefix) {
      return a.rfind(prefix, 0) == 0 ? a.substr(prefix.size()) : std::string();
    };
    std::string v;
    if (!(v = val("--fixed-fps=")).empty()) fixed_fps = std::atof(v.c_str());
    else if (!(v = val("--eps-k=")).empty()) eps_k = std::atof(v.c_str());
    else if (!(v = val("--margin-k=")).empty()) margin_k = std::atof(v.c_str());
    else if (!(v = val("--min-margin-px=")).empty()) min_margin_px = std::atof(v.c_str());
    else if (!(v = val("--min-bars=")).empty()) min_bars = std::atoi(v.c_str());
    else if (!(v = val("--mark-reflections=")).empty()) mark_reflections = std::atoi(v.c_str()) != 0;
    else if (!(v = val("--tracker-xy-margin=")).empty()) tracker_xy_margin = std::atof(v.c_str());
    else if (!(v = val("--tracker-z-half=")).empty()) tracker_z_half = std::atof(v.c_str());
    else if (a == "--rotate-180") rotate_180 = true;
    else {
      int n = std::atoi(a.c_str());
      if (n > 0) max_frames = n;
    }
  }
  if (mode != "global" && mode != "oracle_vehicle" && mode != "tracker_roi" && mode != "bar_cluster") {
    std::printf("未知 mode: %s\n", mode.c_str());
    return 1;
  }

  tools::logger()->set_level(tools::LogLevel::warn);
  try {
    tools::apply_runtime_config(tools::load(config_path));
    auto_aim::Transform transform(config_path);
    transform.set_gimbal_angles(0.0, 0.0);
    auto_aim::TraditionalDetector detector(config_path);
    auto_aim::Solver solver(config_path, transform);
    auto_aim::Tracker tracker(config_path);
    auto annotations = load_annotations(ann_path);

    cv::VideoCapture capture(video_path, cv::CAP_FFMPEG);
    if (!capture.isOpened()) {
      std::printf("打不开视频: %s\n", video_path.c_str());
      return 1;
    }
    const int W = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_WIDTH));
    const int H = static_cast<int>(capture.get(cv::CAP_PROP_FRAME_HEIGHT));
    std::printf(
      "hybrid_roi_probe mode=%s video=%s ann=%s frames=%d size=%dx%d eps_k=%.2f margin_k=%.2f "
      "min_bars=%d mark_reflections=%d\n",
      mode.c_str(), video_path.c_str(), ann_path.c_str(), max_frames, W, H, eps_k, margin_k,
      min_bars, mark_reflections ? 1 : 0);

    std::ofstream jsonl(out_prefix + ".jsonl");
    std::ofstream summary(out_prefix + ".json");
    const auto fixed_t0 = std::chrono::steady_clock::now();

    // 汇总统计
    int frames = 0, fallback_frames = 0, rois_total = 0;
    int gt_armor_total = 0, gt_armor_cov = 0, gt_armor_full = 0;
    int gt_vehicle_total = 0, gt_vehicle_cov = 0;
    int gt_armor_matched = 0;
    int det_total = 0, det_tp = 0, det_ref = 0, det_cross = 0, det_other = 0;
    int sel_frames = 0, sel_tp = 0, sel_ref = 0, sel_cross = 0, sel_other = 0;
    double roi_iou_sum = 0;
    int roi_matched = 0, roi_extra = 0, roi_ref_inside = 0;
    double roi_area_sum = 0;
    std::set<int> all_ids, conf_ids;
    int selected_changes = 0, prev_selected = -1;
    int tracking_frames = 0, temp_lost_frames = 0, lost_frames = 0;
    double sel_ratio_sum = 0, sel_wpx_sum = 0, sel_z_sum = 0, sel_dist_sum = 0;

    cv::Mat img;
    while (frames < max_frames && capture.read(img)) {
      if (rotate_180) cv::rotate(img, img, cv::ROTATE_180);
      const int idx = frames;
      const std::chrono::steady_clock::time_point timestamp =
        fixed_t0 + std::chrono::microseconds(static_cast<long long>(frames * 1e6 / fixed_fps));
      ++frames;

      FrameAnn ann;
      if (idx < static_cast<int>(annotations.size())) ann = annotations[idx];

      // ---- 1) 生成本帧 ROI ----
      std::vector<Box> rois;
      bool fallback = false;
      if (mode == "global") {
        rois.push_back({0, 0, static_cast<float>(W - 1), static_cast<float>(H - 1)});
      } else if (mode == "oracle_vehicle") {
        rois = ann.vehicle_boxes;
        if (rois.empty()) {
          rois.push_back({0, 0, static_cast<float>(W - 1), static_cast<float>(H - 1)});
          fallback = true;
        }
      } else if (mode == "tracker_roi") {
        auto_aim::Projection projection(
          solver.camera_matrix(), solver.distort_coeffs(), transform, img.size());
        rois = tracker_rois(
          tracker, projection, tracker_xy_margin, tracker_z_half, 8.0f, W, H, 6);
        if (rois.empty()) {
          rois.push_back({0, 0, static_cast<float>(W - 1), static_cast<float>(H - 1)});
          fallback = true;
        }
      } else if (mode == "bar_cluster") {
        const auto bars = detector.detect_lightbars(img);
        rois = cluster_rois(
          bars, eps_k, margin_k, min_margin_px, min_bars, mark_reflections, W, H, 6,
          &fallback);
        if (rois.empty()) {
          rois.push_back({0, 0, static_cast<float>(W - 1), static_cast<float>(H - 1)});
          fallback = true;
        }
      }
      if (fallback) ++fallback_frames;
      rois_total += static_cast<int>(rois.size());
      {
        double area = 0;
        for (const auto & r : rois)
          area += std::max(0.0f, r.x2 - r.x1) * std::max(0.0f, r.y2 - r.y1);
        roi_area_sum += area / (static_cast<double>(W) * H);
      }

      // ---- 2) 每个 ROI 内跑传统检测并映射回原图 ----
      std::list<auto_aim::Armor> armors;
      for (const auto & r : rois) {
        const int x0 = std::max(0, static_cast<int>(std::lround(r.x1)));
        const int y0 = std::max(0, static_cast<int>(std::lround(r.y1)));
        const int x1 = std::min(W, static_cast<int>(std::lround(r.x2)) + 1);
        const int y1 = std::min(H, static_cast<int>(std::lround(r.y2)) + 1);
        if (x1 - x0 < 8 || y1 - y0 < 8) continue;
        cv::Mat crop = img(cv::Rect(x0, y0, x1 - x0, y1 - y0));
        auto dets = detector.detect(crop, nullptr);
        for (auto & a : dets) {
          offset_armor(a, static_cast<float>(x0), static_cast<float>(y0));
          armors.push_back(std::move(a));
        }
      }
      // 跨 ROI 去重：中心过近的装甲只保留第一个。
      {
        std::list<auto_aim::Armor> kept;
        for (auto & a : armors) {
          bool dup = false;
          for (const auto & k : kept) {
            if (cv::norm(a.center - k.center) < 10.0) {
              dup = true;
              break;
            }
          }
          if (!dup) kept.push_back(std::move(a));
        }
        armors.swap(kept);
      }

      // ---- 3) Solver + Tracker ----
      int solved = 0;
      for (auto & a : armors) {
        if (solver.solve(a)) ++solved;
      }
      auto targets = tracker.track(armors, timestamp, img.size());
      const auto * tracked = tracker.tracked_armor();

      // ---- 4) 分类/指标 ----
      auto classify = [&](const auto_aim::Armor & a) {
        // 左右灯条是否落在不同 GT 车辆框 → 跨车配对
        int vl = -1, vr = -1;
        for (std::size_t vi = 0; vi < ann.vehicle_boxes.size(); ++vi) {
          if (box_contains(ann.vehicle_boxes[vi], a.left.center, 8) && vl < 0) vl = vi;
          if (box_contains(ann.vehicle_boxes[vi], a.right.center, 8) && vr < 0) vr = vi;
        }
        if (vl >= 0 && vr >= 0 && vl != vr) return 2;
        if (vl >= 0 && vr < 0) {
          // 一内一外：若外侧灯条在反射框内则算反光；否则按跨车/背景处理
          for (const auto & rb : ann.reflection_boxes)
            if (box_contains(rb, a.left.center, 8) || box_contains(rb, a.right.center, 8)) return 1;
          return 2;
        }
        if (vr >= 0 && vl < 0) {
          for (const auto & rb : ann.reflection_boxes)
            if (box_contains(rb, a.left.center, 8) || box_contains(rb, a.right.center, 8)) return 1;
          return 2;
        }
        if (vl >= 0 && vr >= 0) {
          // 两根灯条都在同一车框内：落在反射框 → 反光；落在真板框 → TP；否则其他误配
          for (const auto & rb : ann.reflection_boxes)
            if (box_contains(rb, a.left.center, 8) && box_contains(rb, a.right.center, 8)) return 1;
          for (const auto & ab : ann.armor_boxes)
            if (box_contains(ab, a.center, 12)) return 0;
          return 3;
        }
        // 都不在车框内：反射或背景
        for (const auto & rb : ann.reflection_boxes)
          if (box_contains(rb, a.left.center, 12) || box_contains(rb, a.right.center, 12)) return 1;
        for (const auto & ab : ann.armor_boxes)
          if (box_contains(ab, a.center, 12)) return 0;
        return 3;
      };

      Frag frag;
      frag.frame = idx;
      frag.mode = mode;
      frag.rois = rois;
      frag.gt_vehicle_boxes = ann.vehicle_boxes;
      frag.gt_armor_boxes = ann.armor_boxes;
      frag.gt_reflection_boxes = ann.reflection_boxes;
      frag.gt_armor_vehicle = ann.armor_vehicle;
      frag.fallback_global = fallback;

      // GT 覆盖：真板中心/整框是否在任一 ROI 内；车辆中心覆盖；ROI 覆盖反光框中心
      frag.gt_armor_total = static_cast<int>(ann.armor_boxes.size());
      for (const auto & ab : ann.armor_boxes) {
        cv::Point2f c((ab.x1 + ab.x2) * 0.5f, (ab.y1 + ab.y2) * 0.5f);
        bool cov = false, full = false;
        for (const auto & r : rois) {
          if (box_contains(r, c, 0)) cov = true;
          if (box_contains_box(r, ab, 0)) full = true;
        }
        if (cov) {
          ++gt_armor_cov;
          frag.gt_armor_matched += 1;  // 仅表示 ROI 覆盖，不是检测匹配
        }
        if (full) ++gt_armor_full;
      }
      gt_armor_total += static_cast<int>(ann.armor_boxes.size());
      for (const auto & vb : ann.vehicle_boxes) {
        cv::Point2f c((vb.x1 + vb.x2) * 0.5f, (vb.y1 + vb.y2) * 0.5f);
        ++gt_vehicle_total;
        for (const auto & r : rois)
          if (box_contains(r, c, 0)) {
            ++gt_vehicle_cov;
            break;
          }
      }
      for (const auto & rb : ann.reflection_boxes) {
        cv::Point2f c((rb.x1 + rb.x2) * 0.5f, (rb.y1 + rb.y2) * 0.5f);
        for (const auto & r : rois)
          if (box_contains(r, c, 0)) {
            ++roi_ref_inside;
            break;
          }
      }
      // ROI 与 GT 整车框匹配（贪心 IoU）
      {
        std::vector<bool> used(ann.vehicle_boxes.size(), false);
        for (const auto & r : rois) {
          float best = 0;
          int bi = -1;
          for (std::size_t vi = 0; vi < ann.vehicle_boxes.size(); ++vi) {
            if (used[vi]) continue;
            float iou = box_iou(r, ann.vehicle_boxes[vi]);
            if (iou > best) {
              best = iou;
              bi = static_cast<int>(vi);
            }
          }
          if (bi >= 0 && best > 0.05f) {
            used[bi] = true;
            roi_iou_sum += best;
            ++roi_matched;
          } else {
            ++roi_extra;
          }
        }
      }

      // 检测分类
      for (const auto & a : armors) {
        const int cls = classify(a);
        const cv::Point2f bc = a.left.center;
        const cv::Point2f rc = a.right.center;
        ArmorJson aj;
        aj.center = a.center;
        aj.bar_l = bc;
        aj.bar_r = rc;
        aj.ratio = a.ratio;
        aj.wpx = cv::norm(a.right.center - a.left.center);
        aj.z = a.solved ? a.xyz_in_world[2] : 0.0;
        aj.dist = a.distance;
        aj.reproj = a.reprojection_error;
        aj.solved = a.solved;
        aj.cls = cls;
        frag.det_centers.push_back(aj.center);
        frag.det_bar_l.push_back(aj.bar_l);
        frag.det_bar_r.push_back(aj.bar_r);
        frag.det_ratio.push_back(aj.ratio);
        frag.det_wpx.push_back(aj.wpx);
        frag.det_z.push_back(aj.z);
        frag.det_dist.push_back(aj.dist);
        frag.det_reproj.push_back(aj.reproj);
        frag.det_cls.push_back(aj.cls);
        ++det_total;
        if (cls == 0) ++det_tp;
        else if (cls == 1) ++det_ref;
        else if (cls == 2) ++det_cross;
        else ++det_other;
      }
      frag.det_tp = 0;
      frag.det_reflection = 0;
      frag.det_cross = 0;
      frag.det_other = 0;
      for (int c : frag.det_cls) {
        if (c == 0) ++frag.det_tp;
        else if (c == 1) ++frag.det_reflection;
        else if (c == 2) ++frag.det_cross;
        else ++frag.det_other;
      }

      // GT 真板召回：任一检测中心落在 GT 板框（外扩 12px）
      for (const auto & ab : ann.armor_boxes) {
        bool hit = false;
        for (const auto & a : armors) {
          int c = classify(a);
          if (c == 0 && box_contains(ab, a.center, 12)) {
            hit = true;
            break;
          }
        }
        if (hit) ++gt_armor_matched;
      }

      // 选中目标分类/质量
      if (tracked != nullptr) {
        ++sel_frames;
        const int sc = classify(*tracked);
        frag.selected_cls = sc;
        if (sc == 0) ++sel_tp;
        else if (sc == 1) ++sel_ref;
        else if (sc == 2) ++sel_cross;
        else ++sel_other;
        frag.selected_ratio = tracked->ratio;
        frag.selected_wpx = cv::norm(tracked->right.center - tracked->left.center);
        frag.selected_z = tracked->solved ? tracked->xyz_in_world[2] : 0.0;
        frag.selected_dist = tracked->distance;
        sel_ratio_sum += frag.selected_ratio;
        sel_wpx_sum += frag.selected_wpx;
        sel_z_sum += frag.selected_z;
        sel_dist_sum += frag.selected_dist;
      }
      frag.selected_id = tracker.selected_track_id();
      frag.tracker_state = tracker.state();
      if (frag.tracker_state == "tracking") ++tracking_frames;
      else if (frag.tracker_state == "temp_lost") ++temp_lost_frames;
      else ++lost_frames;
      for (const auto & t : tracker.tracks()) {
        all_ids.insert(t.id);
        if (t.state == "tracking" || t.state == "temp_lost") conf_ids.insert(t.id);
      }
      if (frag.selected_id != prev_selected) {
        if (prev_selected >= 0 || frag.selected_id >= 0) ++selected_changes;
        prev_selected = frag.selected_id;
      }

      // 逐帧 JSONL
      auto jboxes = [](const Boxes & bs) {
        std::ostringstream os;
        os << "[";
        for (std::size_t i = 0; i < bs.size(); ++i) {
          if (i) os << ",";
          os << "[" << bs[i].x1 << "," << bs[i].y1 << "," << bs[i].x2 << "," << bs[i].y2 << "]";
        }
        os << "]";
        return os.str();
      };
      jsonl << "{\"frame\":" << frag.frame << ",\"mode\":\"" << frag.mode << "\",\"rois\":"
            << jboxes(frag.rois) << ",\"fallback\":" << (frag.fallback_global ? "true" : "false")
            << ",\"gt_vehicle_boxes\":" << jboxes(frag.gt_vehicle_boxes)
            << ",\"gt_armor_boxes\":" << jboxes(frag.gt_armor_boxes)
            << ",\"gt_reflection_boxes\":" << jboxes(frag.gt_reflection_boxes)
            << ",\"armors\":[";
      for (std::size_t i = 0; i < frag.det_centers.size(); ++i) {
        if (i) jsonl << ",";
        jsonl << "{\"c\":[" << frag.det_centers[i].x << "," << frag.det_centers[i].y
              << "],\"l\":[" << frag.det_bar_l[i].x << "," << frag.det_bar_l[i].y
              << "],\"r\":[" << frag.det_bar_r[i].x << "," << frag.det_bar_r[i].y
              << "],\"ratio\":" << frag.det_ratio[i] << ",\"wpx\":" << frag.det_wpx[i]
              << ",\"z\":" << frag.det_z[i] << ",\"dist\":" << frag.det_dist[i]
              << ",\"reproj\":" << frag.det_reproj[i] << ",\"cls\":" << frag.det_cls[i] << "}";
      }
      jsonl << "],\"selected_id\":" << frag.selected_id << ",\"tracker_state\":\""
            << frag.tracker_state << "\",\"selected_cls\":" << frag.selected_cls
            << ",\"selected_ratio\":" << frag.selected_ratio
            << ",\"selected_wpx\":" << frag.selected_wpx << ",\"selected_z\":" << frag.selected_z
            << ",\"selected_dist\":" << frag.selected_dist << "}\n";

      if (frames == 1) {
        // 保存首帧叠加图：GT 车框(绿)、GT 板框(青)、GT 反光框(橙)、ROI(黄)
        cv::Mat vis = img.clone();
        auto rect = [](const Box & b) {
          return cv::Rect(
            static_cast<int>(b.x1), static_cast<int>(b.y1), static_cast<int>(b.x2 - b.x1),
            static_cast<int>(b.y2 - b.y1));
        };
        for (const auto & b : ann.vehicle_boxes) cv::rectangle(vis, rect(b), {0, 255, 0}, 2);
        for (const auto & b : ann.armor_boxes) cv::rectangle(vis, rect(b), {255, 255, 0}, 1);
        for (const auto & b : ann.reflection_boxes) cv::rectangle(vis, rect(b), {0, 165, 255}, 1);
        for (const auto & b : rois) cv::rectangle(vis, rect(b), {0, 255, 255}, 2);
        cv::imwrite(out_prefix + "_first.jpg", vis);
      }
    }

    const auto avg = [](double s, int n) { return n > 0 ? s / n : 0.0; };
    const auto pct = [](int a, int b) { return b > 0 ? 100.0 * a / b : 0.0; };
    std::ostringstream os;
    os << std::fixed << std::setprecision(2);
    os << "{\n"
       << "  \"mode\": \"" << mode << "\",\n"
       << "  \"frames\": " << frames << ",\n"
       << "  \"fallback_frames\": " << fallback_frames << ",\n"
       << "  \"rois_total\": " << rois_total << ",\n"
       << "  \"roi_matched\": " << roi_matched << ", \"roi_extra\": " << roi_extra
       << ", \"roi_mean_iou\": " << avg(roi_iou_sum, roi_matched) << ",\n"
       << "  \"roi_area_mean\": " << avg(roi_area_sum, frames) << ",\n"
       << "  \"gt_armor_total\": " << gt_armor_total << ", \"gt_armor_center_covered\": "
       << pct(gt_armor_cov, gt_armor_total) << ", \"gt_armor_full_covered\": "
       << pct(gt_armor_full, gt_armor_total) << ",\n"
       << "  \"gt_vehicle_total\": " << gt_vehicle_total << ", \"gt_vehicle_center_covered\": "
       << pct(gt_vehicle_cov, gt_vehicle_total) << ",\n"
       << "  \"roi_reflection_inside\": " << roi_ref_inside << ",\n"
       << "  \"gt_armor_recall\": " << pct(gt_armor_matched, gt_armor_total) << ",\n"
       << "  \"det_total\": " << det_total << ", \"det_tp\": " << det_tp
       << ", \"det_reflection\": " << det_ref << ", \"det_cross_target\": " << det_cross
       << ", \"det_other\": " << det_other << ",\n"
       << "  \"selected_frames\": " << sel_frames << ", \"selected_tp\": " << sel_tp
       << ", \"selected_reflection\": " << sel_ref << ", \"selected_cross_target\": "
       << sel_cross << ", \"selected_other\": " << sel_other << ",\n"
       << "  \"selected_ratio_mean\": " << avg(sel_ratio_sum, sel_frames)
       << ", \"selected_wpx_mean\": " << avg(sel_wpx_sum, sel_frames)
       << ", \"selected_z_mean\": " << avg(sel_z_sum, sel_frames)
       << ", \"selected_dist_mean\": " << avg(sel_dist_sum, sel_frames) << ",\n"
       << "  \"tracks_all\": " << all_ids.size() << ", \"tracks_confirmed\": " << conf_ids.size()
       << ", \"selected_changes\": " << selected_changes << ", \"tracking_frames\": "
       << tracking_frames << ", \"temp_lost_frames\": " << temp_lost_frames
       << ", \"lost_frames\": " << lost_frames << "\n"
       << "}\n";
    summary << os.str();
    std::printf("=== hybrid_roi_probe %s ===\n%s", mode.c_str(), os.str().c_str());
    return 0;
  } catch (const std::exception & e) {
    std::printf("fatal: %s\n", e.what());
    return 1;
  }
}
