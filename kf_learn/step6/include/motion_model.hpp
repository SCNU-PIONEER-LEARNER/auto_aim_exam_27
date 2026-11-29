#ifndef KF_LEARN__MOTION_MODEL_HPP_
#define KF_LEARN__MOTION_MODEL_HPP_

#include <cmath>

#include <Eigen/Dense>

#include "manifold.hpp"

struct Control
{
  double v{0.0};      // 线速度
  double omega{0.0};  // 角速度
};

// 运动模型：给出"这一小段时间里，状态应该前进多少"
//   delta() : 切空间增量（配合 Manifold::boxplus 使用）
//   F()     : 误差状态的转移雅可比（nd × nd）
class MotionModel
{
public:
  virtual ~MotionModel() = default;

  virtual Eigen::VectorXd delta(
    const Eigen::VectorXd & x, const Control & u, double dt) const = 0;

  virtual Eigen::MatrixXd F(
    const Eigen::VectorXd & x, const Control & u, double dt) const = 0;
};

// 差速小车：x = [px, py, theta]
class UnicycleModel : public MotionModel
{
public:
  Eigen::VectorXd delta(
    const Eigen::VectorXd & x, const Control & u, double dt) const override
  {
    Eigen::VectorXd d(3);
    d(0) = u.v * std::cos(x(2)) * dt;
    d(1) = u.v * std::sin(x(2)) * dt;
    d(2) = u.omega * dt;
    return d;
  }

  Eigen::MatrixXd F(
    const Eigen::VectorXd & x, const Control & u, double dt) const override
  {
    Eigen::MatrixXd f = Eigen::MatrixXd::Identity(3, 3);
    f(0, 2) = -u.v * std::sin(x(2)) * dt;
    f(1, 2) = u.v * std::cos(x(2)) * dt;
    return f;
  }
};

#endif  // KF_LEARN__MOTION_MODEL_HPP_
