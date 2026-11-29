#include "iekf.hpp"

#include <cmath>

Iekf::Iekf(double dt, double q, double r, int max_iter, double eps)
: x_(Eigen::Vector2d::Zero()),
  P_(Eigen::Matrix2d::Identity()),
  max_iter_(max_iter),
  eps_(eps)
{
  F_ << 1.0, dt,
        0.0, 1.0;

  Q_ = Eigen::Matrix2d::Identity() * q;
  R_ << r;
}

double Iekf::h(const Eigen::Vector2d & x)
{
  return x(0) + 0.001 * x(0) * x(0);
}

Eigen::RowVector2d Iekf::H(const Eigen::Vector2d & x)
{
  Eigen::RowVector2d Hx;
  Hx << 1.0 + 0.002 * x(0), 0.0;
  return Hx;
}

void Iekf::predict()
{
  // 和 EKF 一样，只做一次
  x_ = F_ * x_;
  P_ = F_ * P_ * F_.transpose() + Q_;
}

void Iekf::update(double z)
{
  const Eigen::Matrix2d I = Eigen::Matrix2d::Identity();

  // x0 = 预测值，是整个迭代的"锚点"
  const Eigen::Vector2d x0 = x_;
  const Eigen::Matrix2d P_pred = P_;

  Eigen::Vector2d x_cur = x0;
  Eigen::Matrix<double, 1, 1> S;
  Eigen::Vector2d K = Eigen::Vector2d::Zero();

  for (int i = 0; i < max_iter_; ++i) {
    // 1) 在当前迭代点重新线性化
    const Eigen::RowVector2d H_cur = H(x_cur);

    // 2) 残差：注意要加 H_cur * (x_cur - x0)，
    //    这样残差是在"同一个参考点 x0"上比较的（IEKF 的标准写法）
    const double y = z - h(x_cur) + (H_cur * (x_cur - x0));

    // 3) 增益（P 用预测协方差，迭代过程中不变）
    S = H_cur * P_pred * H_cur.transpose() + R_;
    K = P_pred * H_cur.transpose() * S.inverse();

    // 4) 新的迭代点
    const Eigen::Vector2d x_new = x0 + K * y;

    const double step = (x_new - x_cur).norm();
    x_cur = x_new;

    // 5) 收敛就停
    if (step < eps_) {
      break;
    }
  }

  // 收敛之后：写回状态，更新协方差（只做一次）
  x_ = x_cur;
  P_ = (I - K * H(x_cur)) * P_pred;
}

void Iekf::reset(const Eigen::Vector2d & x0)
{
  x_ = x0;
  P_ = Eigen::Matrix2d::Identity();
}
