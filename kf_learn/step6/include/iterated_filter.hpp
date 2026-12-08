#ifndef KF_LEARN__ITERATED_FILTER_HPP_
#define KF_LEARN__ITERATED_FILTER_HPP_

#include <cassert>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "ikalman_filter.hpp"
#include "manifold.hpp"
#include "measurement_model.hpp"
#include "motion_model.hpp"

// 唯一的滤波器实现：维度、流形、观测、迭代次数全部由外部给
class IteratedFilter : public IKalmanFilter
{
public:
  IteratedFilter(
    std::shared_ptr<const Manifold> manifold,
    std::shared_ptr<const MotionModel> motion,
    const Eigen::VectorXd & q_diag,
    int max_iter = 1,
    double eps = 1e-9)
  : manifold_(std::move(manifold)),
    motion_(std::move(motion)),
    max_iter_(max_iter),
    eps_(eps)
  {
    const int nd = manifold_->tangentDim();
    assert(q_diag.size() == nd && "Q 的维数必须等于误差维数");

    x_ = Eigen::VectorXd::Zero(manifold_->stateDim());
    P_ = Eigen::MatrixXd::Identity(nd, nd);
    Q_ = q_diag.asDiagonal();
  }

  void predict(const Control & u, double dt) override
  {
    // 名义状态在流形上前进
    x_ = manifold_->boxplus(x_, motion_->delta(x_, u, dt));

    // 误差状态协方差传播
    const Eigen::MatrixXd F = motion_->F(x_, u, dt);
    P_ = F * P_ * F.transpose() + Q_;
  }

  void update(const MeasurementModel & model, const Eigen::VectorXd & z) override
  {
    const int nd = manifold_->tangentDim();
    const int m = model.dim();
    assert(z.size() == m && "观测维数不匹配");

    const std::vector<int> idx = model.observedStates();

    Eigen::VectorXd delta = Eigen::VectorXd::Zero(nd);
    Eigen::MatrixXd K = Eigen::MatrixXd::Zero(nd, m);

    for (int it = 0; it < max_iter_; ++it) {
      const Eigen::VectorXd x_i = manifold_->boxplus(x_, delta);
      const Eigen::VectorXd z_pred = model.h(x_i);

      Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m, nd);
      scatter(model.Hlocal(x_i), idx, H);

      const Eigen::VectorXd r = model.residual(z, z_pred) + H * delta;

      const Eigen::MatrixXd S = H * P_ * H.transpose() + model.R();
      K = P_ * H.transpose() * S.inverse();

      const Eigen::VectorXd delta_new = K * r;
      const double step = (delta_new - delta).norm();
      delta = delta_new;

      if (step < eps_) {
        break;
      }
    }

    // 注入 + 归零（delta 是局部变量）
    x_ = manifold_->boxplus(x_, delta);

    // 协方差在收敛点更新一次
    Eigen::MatrixXd H_final = Eigen::MatrixXd::Zero(m, nd);
    scatter(model.Hlocal(x_), idx, H_final);
    P_ = (Eigen::MatrixXd::Identity(nd, nd) - K * H_final) * P_;
  }

  const Eigen::VectorXd & state() const override { return x_; }
  const Eigen::MatrixXd & covariance() const override { return P_; }

private:
  // 把 m×k 的局部雅可比，按 idx 散射到 m×nd 的全局雅可比
  static void scatter(
    const Eigen::MatrixXd & local, const std::vector<int> & idx, Eigen::MatrixXd & global)
  {
    assert(static_cast<int>(idx.size()) == local.cols());
    for (size_t j = 0; j < idx.size(); ++j) {
      global.col(idx[j]) = local.col(j);
    }
  }

  std::shared_ptr<const Manifold> manifold_;
  std::shared_ptr<const MotionModel> motion_;
  Eigen::VectorXd x_;
  Eigen::MatrixXd P_;
  Eigen::MatrixXd Q_;
  int max_iter_;
  double eps_;
};

#endif  // KF_LEARN__ITERATED_FILTER_HPP_
