#include "tools/extended_kalman_filter.hpp"

#include <stdexcept>
#include <string>

// ============================================================================
// 通用 EKF/线性 KF 框架
//
// 状态 x (n x 1)，协方差 P (n x n)。本项目 Target 用 6 维匀速模型，
// 所以 F/H 都是线性的；接口仍保留通用 predict/update 形式，后续换非线性
// 观测时只需在 Target 里构造对应的 F/H/雅可比。
//
// 预测：
//   x = F x
//   P = F P F^T + Q
//
// 更新：
//   S = H P H^T + R
//   K = P H^T S^-1
//   x = x + K (z - H x)
//   P = (I-KH) P (I-KH)^T + K R K^T   ← Joseph 形式，比 (I-KH)P 更稳
// ============================================================================

namespace tools
{
ExtendedKalmanFilter::ExtendedKalmanFilter(const cv::Mat & x0, const cv::Mat & P0)
: x(x0.clone()), P(P0.clone())
{
  if (x.type() != CV_64F) x.convertTo(x, CV_64F);
  if (P.type() != CV_64F) P.convertTo(P, CV_64F);
}

ExtendedKalmanFilter::ExtendedKalmanFilter(const ExtendedKalmanFilter & other)
: x(other.x.clone()), P(other.P.clone())
{
}

ExtendedKalmanFilter & ExtendedKalmanFilter::operator=(const ExtendedKalmanFilter & other)
{
  if (this != &other) {
    x = other.x.clone();
    P = other.P.clone();
  }
  return *this;
}

bool ExtendedKalmanFilter::valid() const { return !x.empty() && !P.empty(); }

cv::Mat ExtendedKalmanFilter::symmetrize(const cv::Mat & matrix)
{
  return (matrix + matrix.t()) * 0.5;
}

cv::Mat ExtendedKalmanFilter::predict(const cv::Mat & F, const cv::Mat & Q)
{
  // 线性预测；F 的维度必须和 x 一致，Q 必须同维方阵。
  if (!valid()) throw std::runtime_error("EKF::predict called before initialization");
  if (F.rows != x.rows || F.cols != x.rows) throw std::runtime_error("EKF::predict F size mismatch");
  if (Q.rows != x.rows || Q.cols != x.rows) throw std::runtime_error("EKF::predict Q size mismatch");

  x = F * x;
  P = symmetrize(F * P * F.t() + Q);
  return x;
}

cv::Mat ExtendedKalmanFilter::update(const cv::Mat & z, const cv::Mat & H, const cv::Mat & R)
{
  // 量测更新：z 是观测，H 是观测矩阵，R 是量测噪声协方差。
  // 返回值是 innovation (z - H x)，调试时可用于 NIS/异常检测。
  if (!valid()) throw std::runtime_error("EKF::update called before initialization");
  if (H.cols != x.rows || H.rows != z.rows) throw std::runtime_error("EKF::update H size mismatch");
  if (R.rows != z.rows || R.cols != z.rows) throw std::runtime_error("EKF::update R size mismatch");

  const cv::Mat innovation = z - H * x;
  const cv::Mat S = H * P * H.t() + R;
  const cv::Mat K = P * H.t() * S.inv(cv::DECOMP_SVD);

  x = x + K * innovation;

  const cv::Mat I = cv::Mat::eye(x.rows, x.rows, CV_64F);
  const cv::Mat I_KH = I - K * H;
  P = symmetrize(I_KH * P * I_KH.t() + K * R * K.t());

  return innovation;
}
}  // namespace tools
