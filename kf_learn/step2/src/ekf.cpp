#include "ekf.hpp"

Ekf::Ekf(double dt, double q, double r)
: x_(Eigen::Vector2d::Zero()),
  P_(Eigen::Matrix2d::Identity())
{
  F_ << 1.0, dt,
        0.0, 1.0;

  Q_ = Eigen::Matrix2d::Identity() * q;

  H_ << 1.0, 0.0;

  R_ << r;
}

void Ekf::predict()
{
  x_ = F_ * x_;
  P_ = F_ * P_ * F_.transpose() + Q_;
}

void Ekf::update(double z)
{
  const double y = z - (H_ * x_);
  const Eigen::Matrix<double, 1, 1> S = H_ * P_ * H_.transpose() + R_;
  const Eigen::Vector2d K = P_ * H_.transpose() * S.inverse();

  x_ = x_ + K * y;
  P_ = (Eigen::Matrix2d::Identity() - K * H_) * P_;
}

void Ekf::reset(const Eigen::Vector2d & x0)
{
  x_ = x0;
  P_ = Eigen::Matrix2d::Identity();
}
