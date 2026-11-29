#ifndef KF_LEARN__MEASUREMENT_MODEL_HPP_
#define KF_LEARN__MEASUREMENT_MODEL_HPP_

#include <cmath>

// 观测模型：h(x) 和它的雅可比
class MeasurementModel
{
public:
  virtual ~MeasurementModel() = default;

  virtual double predict(double x) const = 0;    // h(x)
  virtual double jacobian(double x) const = 0;   // dh/dx
  virtual double noise() const = 0;              // R
};

// 本示例用：z = x + 0.05 sin(x) + 噪声
class SineMeasurementModel : public MeasurementModel
{
public:
  explicit SineMeasurementModel(double r) : r_(r) {}

  double predict(double x) const override { return x + 0.05 * std::sin(x); }
  double jacobian(double x) const override { return 1.0 + 0.05 * std::cos(x); }
  double noise() const override { return r_; }

private:
  double r_;
};

#endif  // KF_LEARN__MEASUREMENT_MODEL_HPP_
