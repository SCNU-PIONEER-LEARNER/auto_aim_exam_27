// 第 6 步：动态维度 + 块索引 + 四种滤波器预设
//
// 状态：x = [px, py, theta]      nx = 3
// 误差：dx = [dpx, dpy, dtheta]  nd = 3
// 观测：路标（距离+方位，非线性）、GPS（位置，线性）
//
// 滤波器内部不出现任何具体维度，全部由 Manifold / Model 提供。

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "filter_factory.hpp"
#include "ikalman_filter.hpp"
#include "manifold.hpp"
#include "measurement_model.hpp"
#include "motion_model.hpp"

struct Case
{
  const char * name;
  FilterType type;
};

int main()
{
  const double dt = 0.1;
  const int N = 300;
  const Control u{1.0, 0.4};   // 线速度 1 m/s，角速度 0.4 rad/s

  const LandmarkModel landmark(6.0, 4.0, 0.10, 0.03);
  const GpsModel gps(0.05);

  // ---------- 生成真值与测量 ----------
  std::vector<Eigen::Vector3d> truth;
  std::vector<Eigen::Vector2d> z_lm;
  std::vector<Eigen::Vector2d> z_gps;

  {
    std::mt19937 gen(3);
    std::normal_distribution<double> n_r(0.0, 0.10);
    std::normal_distribution<double> n_b(0.0, 0.03);
    std::normal_distribution<double> n_g(0.0, 0.05);

    UnicycleModel motion;
    Eigen::VectorXd x = Eigen::VectorXd::Zero(3);

    for (int k = 0; k < N; ++k) {
      // 真值推进（统一用 wrap 保证角度在 (-pi, pi]）
      x = x + motion.delta(x, u, dt);
      x(2) = kf_learn::wrap(x(2));

      truth.push_back(Eigen::Vector3d(x(0), x(1), x(2)));

      const Eigen::VectorXd zp = landmark.h(x);
      z_lm.push_back(Eigen::Vector2d(zp(0) + n_r(gen), zp(1) + n_b(gen)));
      z_gps.push_back(Eigen::Vector2d(x(0) + n_g(gen), x(1) + n_g(gen)));
    }
  }

  // ---------- 四个滤波器 ----------
  const Eigen::Vector3d q_diag(1e-4, 1e-4, 1e-4);

  const std::vector<Case> cases = {
    {"EKF", FilterType::Ekf},
    {"IEKF", FilterType::Iekf},
    {"ESKF", FilterType::Eskf},
    {"IESKF", FilterType::Ieskf},
  };

  std::cout << std::fixed << std::setprecision(4);

  for (const auto & c : cases) {
    std::unique_ptr<IKalmanFilter> filter = makeFilter(c.type, q_diag, 5);

    double pos_sq = 0.0;
    double th_sq = 0.0;
    double pos_max = 0.0;

    for (int k = 0; k < N; ++k) {
      filter->predict(u, dt);
      filter->update(landmark, z_lm[k]);
      filter->update(gps, z_gps[k]);

      const Eigen::VectorXd & est = filter->state();
      const Eigen::Vector3d & gt = truth[k];

      const double ex = est(0) - gt(0);
      const double ey = est(1) - gt(1);
      const double eth = kf_learn::wrap(est(2) - gt(2));

      const double e2 = ex * ex + ey * ey;
      pos_sq += e2;
      th_sq += eth * eth;
      pos_max = std::max(pos_max, std::sqrt(e2));
    }

    std::cout << std::left << std::setw(7) << c.name
              << " RMSE_pos = " << std::setw(8) << std::sqrt(pos_sq / N)
              << " RMSE_th = " << std::setw(8) << std::sqrt(th_sq / N)
              << " MAX_pos = " << std::setw(8) << pos_max
              << " P维度 = " << filter->covariance().rows()
              << "\n";
  }

  return 0;
}
