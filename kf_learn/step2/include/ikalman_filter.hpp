#ifndef KF_LEARN__IKALMAN_FILTER_HPP_
#define KF_LEARN__IKALMAN_FILTER_HPP_

#include <Eigen/Dense>

// 滤波器接口：调用方只依赖这个
class IKalmanFilter
{
public:
  virtual ~IKalmanFilter() = default;

  // 时间更新：用模型往前推一步
  virtual void predict() = 0;

  // 量测更新：用观测量修正状态
  virtual void update(double z) = 0;

  // 读状态 / 协方差
  virtual Eigen::Vector2d state() const = 0;
  virtual Eigen::Matrix2d covariance() const = 0;

  // 重置
  virtual void reset(const Eigen::Vector2d & x0) = 0;
};

#endif  // KF_LEARN__IKALMAN_FILTER_HPP_
