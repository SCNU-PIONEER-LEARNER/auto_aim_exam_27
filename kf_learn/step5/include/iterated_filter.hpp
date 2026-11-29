#ifndef KF_LEARN__ITERATED_FILTER_HPP_
#define KF_LEARN__ITERATED_FILTER_HPP_

#include <cmath>
#include <memory>
#include <utility>

#include "ikalman_filter.hpp"
#include "manifold.hpp"
#include "measurement_model.hpp"

// 唯一的滤波器实现，用两个参数覆盖四种算法：
//
//   欧氏流形 + 迭代 1 次  → EKF
//   欧氏流形 + 迭代 N 次  → IEKF
//   角度流形 + 迭代 1 次  → ESKF
//   角度流形 + 迭代 N 次  → IESKF
class IteratedFilter : public IKalmanFilter
{
public:
  IteratedFilter(
    std::shared_ptr<const Manifold> manifold,
    std::shared_ptr<const MeasurementModel> model,
    double process_noise,
    int max_iter)
  : manifold_(std::move(manifold)),
    model_(std::move(model)),
    q_(process_noise),
    max_iter_(max_iter) {}

  void predict(double omega, double dt) override
  {
    x_ = manifold_->boxplus(x_, omega * dt);   // 名义状态在流形上推进
    P_ += q_;                                   // 误差状态协方差传播
  }

  void update(double z) override
  {
    double delta = 0.0;   // 误差状态，每次从 0 开始
    double H = 0.0;
    double K = 0.0;

    for (int i = 0; i < max_iter_; ++i) {
      const double x_i = manifold_->boxplus(x_, delta);
      const double h = model_->predict(x_i);

      H = model_->jacobian(x_i);
      // 残差：先流形做差，再把"已经走掉的 delta"补回来
      const double r = manifold_->boxminus(z, h) + H * delta;

      const double S = H * P_ * H + model_->noise();
      K = P_ * H / S;

      const double delta_new = K * r;
      const double step = std::fabs(delta_new - delta);
      delta = delta_new;

      if (step < 1e-12) {
        break;
      }
    }

    // 注入 + 归零（delta 是局部变量，函数返回即清零）
    x_ = manifold_->boxplus(x_, delta);

    // 协方差只在收敛点更新一次
    H = model_->jacobian(x_);
    P_ = (1.0 - K * H) * P_;
  }

  double state() const override { return x_; }

private:
  std::shared_ptr<const Manifold> manifold_;
  std::shared_ptr<const MeasurementModel> model_;
  double x_{0.0};
  double P_{1.0};
  double q_;
  int max_iter_;
};

#endif  // KF_LEARN__ITERATED_FILTER_HPP_
