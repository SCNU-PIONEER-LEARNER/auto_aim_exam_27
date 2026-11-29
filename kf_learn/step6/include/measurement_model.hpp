#ifndef KF_LEARN__MEASUREMENT_MODEL_HPP_
#define KF_LEARN__MEASUREMENT_MODEL_HPP_

#include <vector>

#include <Eigen/Dense>

#include "manifold.hpp"

// 观测模型：一个传感器一份，自己定义物理公式
//
//   h(x)              : 从状态算出"应该测到多少"（m 维）
//   Hlocal(x)         : 只对自己观测的那几个状态求导（m × k）
//   observedStates()  : 我观测的是全局状态的哪几维（块索引）
//   R()               : 观测噪声（m × m）
//   residual(z, h)    : 残差，默认欧氏相减，角度类可重写为 wrap
class MeasurementModel
{
public:
  virtual ~MeasurementModel() = default;

  virtual Eigen::VectorXd h(const Eigen::VectorXd & x) const = 0;
  virtual Eigen::MatrixXd Hlocal(const Eigen::VectorXd & x) const = 0;
  virtual std::vector<int> observedStates() const = 0;
  virtual Eigen::MatrixXd R() const = 0;

  virtual Eigen::VectorXd residual(
    const Eigen::VectorXd & z, const Eigen::VectorXd & z_pred) const
  {
    return z - z_pred;
  }

  int dim() const { return static_cast<int>(R().rows()); }
};

// ① 路标观测：测距离 + 方位角（非线性，观测 [px, py, theta]）
class LandmarkModel : public MeasurementModel
{
public:
  LandmarkModel(double lx, double ly, double sigma_range, double sigma_bearing)
  : lx_(lx), ly_(ly), sr_(sigma_range), sb_(sigma_bearing) {}

  Eigen::VectorXd h(const Eigen::VectorXd & x) const override
  {
    const double dx = lx_ - x(0);
    const double dy = ly_ - x(1);
    Eigen::VectorXd z(2);
    z(0) = std::sqrt(dx * dx + dy * dy);
    z(1) = std::atan2(dy, dx) - x(2);
    return z;
  }

  Eigen::MatrixXd Hlocal(const Eigen::VectorXd & x) const override
  {
    const double dx = lx_ - x(0);
    const double dy = ly_ - x(1);
    const double r2 = dx * dx + dy * dy;
    const double r = std::sqrt(r2);

    Eigen::MatrixXd h(2, 3);
    h(0, 0) = -dx / r;
    h(0, 1) = -dy / r;
    h(0, 2) = 0.0;

    h(1, 0) = dy / r2;
    h(1, 1) = -dx / r2;
    h(1, 2) = -1.0;
    return h;
  }

  std::vector<int> observedStates() const override { return {0, 1, 2}; }

  Eigen::MatrixXd R() const override
  {
    Eigen::MatrixXd r(2, 2);
    r << sr_ * sr_, 0.0,
         0.0, sb_ * sb_;
    return r;
  }


private:
  double lx_, ly_, sr_, sb_;
};

// ② GPS：直接测位置（线性，只观测 [px, py]）
class GpsModel : public MeasurementModel
{
public:
  explicit GpsModel(double sigma) : sigma_(sigma) {}

  Eigen::VectorXd h(const Eigen::VectorXd & x) const override
  {
    Eigen::VectorXd z(2);
    z(0) = x(0);
    z(1) = x(1);
    return z;
  }

  Eigen::MatrixXd Hlocal(const Eigen::VectorXd &) const override
  {
    return Eigen::MatrixXd::Identity(2, 2);
  }

  std::vector<int> observedStates() const override { return {0, 1}; }

  Eigen::MatrixXd R() const override
  {
    return Eigen::MatrixXd::Identity(2, 2) * sigma_ * sigma_;
  }

private:
  double sigma_;
};

#endif  // KF_LEARN__MEASUREMENT_MODEL_HPP_


