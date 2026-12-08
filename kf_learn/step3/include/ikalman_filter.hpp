#ifndef KF_LEARN__IKALMAN_FILTER_HPP_
#define KF_LEARN__IKALMAN_FILTER_HPP_

#include <Eigen/Dense>

// 滤波器接口：调用方只依赖这个
class IKalmanFilter
{
public:
  virtual ~IKalmanFilter() = default;

  virtual void predict() = 0;
  virtual void update(double z) = 0;

  virtual Eigen::Vector2d state() const = 0;
  virtual Eigen::Matrix2d covariance() const = 0;

  virtual void reset(const Eigen::Vector2d & x0) = 0;
};

#endif  // KF_LEARN__IKALMAN_FILTER_HPP_
