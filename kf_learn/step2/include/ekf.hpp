#ifndef KF_LEARN__EKF_HPP_
#define KF_LEARN__EKF_HPP_

#include "ikalman_filter.hpp"

// 标准 EKF：一次线性化，一次更新
class Ekf : public IKalmanFilter
{
public:
  Ekf(double dt, double q, double r);

  void predict() override;
  void update(double z) override;

  Eigen::Vector2d state() const override { return x_; }
  Eigen::Matrix2d covariance() const override { return P_; }
  void reset(const Eigen::Vector2d & x0) override;

private:
  Eigen::Vector2d x_;         // [p, v]
  Eigen::Matrix2d P_;
  Eigen::Matrix2d F_;
  Eigen::Matrix2d Q_;
  Eigen::RowVector2d H_;
  Eigen::Matrix<double, 1, 1> R_;
};

#endif  // KF_LEARN__EKF_HPP_
