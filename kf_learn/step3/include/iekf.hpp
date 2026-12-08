#ifndef KF_LEARN__IEKF_HPP_
#define KF_LEARN__IEKF_HPP_

#include "ikalman_filter.hpp"

// 迭代 EKF：在量测更新里反复重新线性化
class Iekf : public IKalmanFilter
{
public:
  Iekf(double dt, double q, double r, int max_iter = 5, double eps = 1e-6);

  void predict() override;
  void update(double z) override;

  Eigen::Vector2d state() const override { return x_; }
  Eigen::Matrix2d covariance() const override { return P_; }
  void reset(const Eigen::Vector2d & x0) override;

  // 非线性观测：h(p) = p + 0.001 * p^2
  static double h(const Eigen::Vector2d & x);
  static Eigen::RowVector2d H(const Eigen::Vector2d & x);

private:
  Eigen::Vector2d x_;
  Eigen::Matrix2d P_;
  Eigen::Matrix2d F_;
  Eigen::Matrix2d Q_;
  Eigen::Matrix<double, 1, 1> R_;
  int max_iter_;
  double eps_;
};

#endif  // KF_LEARN__IEKF_HPP_
