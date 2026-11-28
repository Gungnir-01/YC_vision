// tools/extended_kalman_filter.hpp — 基于 cv::Mat 的通用卡尔曼/EKF 框架
//
// 本项目 Target 使用线性匀速模型，因此只需要 predict(F,Q) 与 update(z,H,R)。
// 保留 EKF 的通用形式，后续若换成非线性观测（球坐标等），可在此基础上扩展。
#ifndef TOOLS__EXTENDED_KALMAN_FILTER_HPP
#define TOOLS__EXTENDED_KALMAN_FILTER_HPP

#include <opencv2/core.hpp>

namespace tools
{
class ExtendedKalmanFilter
{
public:
  cv::Mat x;  // state, n x 1, CV_64F
  cv::Mat P;  // covariance, n x n, CV_64F

  ExtendedKalmanFilter() = default;
  ExtendedKalmanFilter(const cv::Mat & x0, const cv::Mat & P0);

  ExtendedKalmanFilter(const ExtendedKalmanFilter & other);
  ExtendedKalmanFilter & operator=(const ExtendedKalmanFilter & other);
  ExtendedKalmanFilter(ExtendedKalmanFilter && other) noexcept = default;
  ExtendedKalmanFilter & operator=(ExtendedKalmanFilter && other) noexcept = default;

  bool valid() const;

  // x = F x; P = F P F^T + Q
  cv::Mat predict(const cv::Mat & F, const cv::Mat & Q);

  // K = P H^T (H P H^T + R)^-1
  // x = x + K (z - H x)
  // P = (I-KH) P (I-KH)^T + K R K^T
  cv::Mat update(const cv::Mat & z, const cv::Mat & H, const cv::Mat & R);

private:
  static cv::Mat symmetrize(const cv::Mat & matrix);
};
}  // namespace tools

#endif  // TOOLS__EXTENDED_KALMAN_FILTER_HPP
