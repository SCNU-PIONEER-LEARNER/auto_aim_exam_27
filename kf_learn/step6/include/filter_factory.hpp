#ifndef KF_LEARN__FILTER_FACTORY_HPP_
#define KF_LEARN__FILTER_FACTORY_HPP_

#include <memory>

#include <Eigen/Dense>

#include "iterated_filter.hpp"
#include "manifold.hpp"
#include "motion_model.hpp"

// 唯一知道"有哪些滤波器"的地方
enum class FilterType
{
  Ekf,    // 欧氏流形 + 1 次迭代
  Iekf,   // 欧氏流形 + N 次迭代
  Eskf,   // 位姿流形（角度 wrap）+ 1 次
  Ieskf   // 位姿流形（角度 wrap）+ N 次
};

inline std::unique_ptr<IKalmanFilter> makeFilter(
  FilterType type, const Eigen::VectorXd & q_diag, int max_iter = 5)
{
  auto motion = std::make_shared<UnicycleModel>();

  switch (type) {
    case FilterType::Ekf:
      return std::make_unique<IteratedFilter>(
        std::make_shared<EuclideanManifold>(3), motion, q_diag, 1);

    case FilterType::Iekf:
      return std::make_unique<IteratedFilter>(
        std::make_shared<EuclideanManifold>(3), motion, q_diag, max_iter);

    case FilterType::Eskf:
      return std::make_unique<IteratedFilter>(
        std::make_shared<PlanarPoseManifold>(), motion, q_diag, 1);

    case FilterType::Ieskf:
    default:
      return std::make_unique<IteratedFilter>(
        std::make_shared<PlanarPoseManifold>(), motion, q_diag, max_iter);
  }
}

#endif  // KF_LEARN__FILTER_FACTORY_HPP_
