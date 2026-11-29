#ifndef KF_LEARN__IKALMAN_FILTER_HPP_
#define KF_LEARN__IKALMAN_FILTER_HPP_

#include <Eigen/Dense>

#include "motion_model.hpp"

class MeasurementModel;

// 滤波器接口：调用方只依赖它
class IKalmanFilter
{
public:
  virtual ~IKalmanFilter() = default;

  virtual void predict(const Control & u, double dt) = 0;
  virtual void update(const MeasurementModel & model, const Eigen::VectorXd & z) = 0;

  virtual const Eigen::VectorXd & state() const = 0;
  virtual const Eigen::MatrixXd & covariance() const = 0;
};

#endif  // KF_LEARN__IKALMAN_FILTER_HPP_
