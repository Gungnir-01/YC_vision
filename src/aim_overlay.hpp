// src/aim_overlay.hpp — aim_view 的 EKF/提前弹道/开火叠加层内部接口
#ifndef SRC__AIM_OVERLAY_HPP
#define SRC__AIM_OVERLAY_HPP

#include <opencv2/core.hpp>

#include "src/aim_view.hpp"

namespace aim_view::detail
{
// 右侧面板布局；图像过小时 right_panel=false，只画图像叠加层。
struct Layout
{
  bool right_panel = false;
  bool mini_plots = false;
  int x = 0;
  int y = 140;
  int w = 464;
  int metrics_h = 200;
  int mini_y = 350;
  int mini_h = 170;
  int mini_w = 224;
  int side_x = 0;
  int fire_y = 530;
  int fire_h = 130;
  int legend_y = 668;
  int legend_h = 46;
};

Layout layout_for(cv::Size image_size);

// 底层：目标未来轨迹、弹道弧、EKF 协方差椭圆（在候选/锁定框之前画）。
void draw_paths(cv::Mat & img, const DebugOverlay & overlay);

// 前景：EKF 当前点/速度箭头/提前向量/预测命中点及短标签（在检测框/雷达之后画）。
void draw_markers(cv::Mat & img, const DebugOverlay & overlay, const Info & info);

// 右列：EKF/AIM 指标、俯视/侧视 mini-plot、开火/链路、图例（在 HUD 之后画）。
void draw_panels(cv::Mat & img, const DebugOverlay & overlay, const Info & info);
}  // namespace aim_view::detail

#endif  // SRC__AIM_OVERLAY_HPP
