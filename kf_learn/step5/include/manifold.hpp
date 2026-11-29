#ifndef KF_LEARN__MANIFOLD_HPP_
#define KF_LEARN__MANIFOLD_HPP_

#include <cmath>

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

// 流形：决定状态怎么"加"
class Manifold
{
public:
  virtual ~Manifold() = default;
  virtual double boxplus(double x, double d) const = 0;    // ⊞
  virtual double boxminus(double a, double b) const = 0;   // ⊟
};

// 欧氏：普通数，直接加减（EKF / IEKF 用）
class EuclideanManifold : public Manifold
{
public:
  double boxplus(double x, double d) const override { return x + d; }
  double boxminus(double a, double b) const override { return a - b; }
};

// 角度：圆周上，加完要折回 (-pi, pi]（ESKF / IESKF 用）
class AngleManifold : public Manifold
{
public:
  double boxplus(double x, double d) const override { return kf_learn::wrap(x + d); }
  double boxminus(double a, double b) const override { return kf_learn::wrap(a - b); }
};

#endif  // KF_LEARN__MANIFOLD_HPP_
