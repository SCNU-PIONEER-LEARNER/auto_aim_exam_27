#ifndef KF_LEARN__FILTER_FACTORY_HPP_
#define KF_LEARN__FILTER_FACTORY_HPP_

#include <memory>

#include "iterated_filter.hpp"
#include "manifold.hpp"
#include "measurement_model.hpp"

enum class FilterType
{
  Ekf,     // 欧氏 + 1 次
  Iekf,    // 欧氏 + N 次
  Eskf,    // 角度 + 1 次
  Ieskf    // 角度 + N 次
};

// 唯一的"知道有哪些滤波器"的地方
inline std::unique_ptr<IKalmanFilter> makeFilter(FilterType type, double q, double r, int iter = 5)
{
  auto model = std::make_shared<SineMeasurementModel>(r);

  switch (type) {
    case FilterType::Ekf:
      return std::make_unique<IteratedFilter>(
        std::make_shared<EuclideanManifold>(), model, q, 1);

    case FilterType::Iekf:
      return std::make_unique<IteratedFilter>(
        std::make_shared<EuclideanManifold>(), model, q, iter);

    case FilterType::Eskf:
      return std::make_unique<IteratedFilter>(
        std::make_shared<AngleManifold>(), model, q, 1);

    case FilterType::Ieskf:
    default:
      return std::make_unique<IteratedFilter>(
        std::make_shared<AngleManifold>(), model, q, iter);
  }
}

#endif  // KF_LEARN__FILTER_FACTORY_HPP_
