#ifndef KF_LEARN__MANIFOLD_HPP_
#define KF_LEARN__MANIFOLD_HPP_

#include <cmath>

#include <Eigen/Dense>

namespace kf_learn
{
constexpr double kPi = 3.14159265358979323846;

inline double wrap(double a)
{
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}
}  // namespace kf_learn

// 流形：状态在哪个空间里，怎么"加"
//   stateDim()   : 状态用几个数存（比如四元数是 4）
//   tangentDim() : 误差有几个自由方向（比如四元数是 3）
class Manifold
{
public:
  virtual ~Manifold() = default;

  virtual int stateDim() const = 0;
  virtual int tangentDim() const = 0;

  virtual Eigen::VectorXd boxplus(
    const Eigen::VectorXd & x, const Eigen::VectorXd & d) const = 0;
  virtual Eigen::VectorXd boxminus(
    const Eigen::VectorXd & a, const Eigen::VectorXd & b) const = 0;
};

// 欧氏：所有分量都能直接加减（EKF / IEKF 的基线）
class EuclideanManifold : public Manifold
{
public:
  explicit EuclideanManifold(int n) : n_(n) {}

  int stateDim() const override { return n_; }
  int tangentDim() const override { return n_; }

  Eigen::VectorXd boxplus(const Eigen::VectorXd & x, const Eigen::VectorXd & d) const override
  {
    return x + d;
  }

  Eigen::VectorXd boxminus(const Eigen::VectorXd & a, const Eigen::VectorXd & b) const override
  {
    return a - b;
  }

private:
  int n_;
};

// 平面位姿 [px, py, theta]：前两维欧氏，第三维在圆周上
class PlanarPoseManifold : public Manifold
{
public:
  int stateDim() const override { return 3; }
  int tangentDim() const override { return 3; }

  Eigen::VectorXd boxplus(const Eigen::VectorXd & x, const Eigen::VectorXd & d) const override
  {
    Eigen::VectorXd r = x + d;
    r(2) = kf_learn::wrap(x(2) + d(2));
    return r;
  }

  Eigen::VectorXd boxminus(const Eigen::VectorXd & a, const Eigen::VectorXd & b) const override
  {
    Eigen::VectorXd r = a - b;
    r(2) = kf_learn::wrap(a(2) - b(2));
    return r;
  }
};

#endif  // KF_LEARN__MANIFOLD_HPP_
