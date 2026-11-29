// 第 3 步：对比 EKF 与 IEKF
//
// 关键点：EKF == IEKF 在 max_iter = 1 时。
// 所以这里用同一个类 Iekf，只是迭代次数不同。

#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <vector>

#include "iekf.hpp"
#include "ikalman_filter.hpp"

int main()
{
  const double dt = 0.1;
  const int    N  = 200;
  const double true_v = 1.0;

  // ---------- 1. 先生成整段测量（两个滤波器看同一份数据） ----------
  std::vector<double> z_list;
  std::vector<double> p_true_list;

  double true_p = 0.0;
  std::mt19937 gen(42);
  std::normal_distribution<double> noise(0.0, std::sqrt(0.1));

  for (int k = 0; k < N; ++k) {
    true_p += true_v * dt;
    p_true_list.push_back(true_p);
    z_list.push_back(Iekf::h(Eigen::Vector2d(true_p, true_v)) + noise(gen));
  }

  // ---------- 2. 造两个滤波器 ----------
  // 迭代 1 次 = EKF
  std::unique_ptr<IKalmanFilter> ekf  = std::make_unique<Iekf>(dt, 0.001, 0.1, 1);
  // 迭代 5 次 = IEKF
  std::unique_ptr<IKalmanFilter> iekf = std::make_unique<Iekf>(dt, 0.001, 0.1, 5);

  double raw_err = 0.0, ekf_err = 0.0, iekf_err = 0.0;

  for (int k = 0; k < N; ++k) {
    const double z = z_list[k];
    const double tp = p_true_list[k];

    ekf->predict();
    ekf->update(z);

    iekf->predict();
    iekf->update(z);

    // 测量误差：z 是 h(p) 域，先线性化回 p 域再比（近似）
    const double z_as_p = z - 0.001 * z * z;
    raw_err  += (z_as_p - tp) * (z_as_p - tp);
    ekf_err  += (ekf->state()(0) - tp) * (ekf->state()(0) - tp);
    iekf_err += (iekf->state()(0) - tp) * (iekf->state()(0) - tp);
  }

  std::cout << "RMSE 测量 : " << std::sqrt(raw_err  / N) << "\n";
  std::cout << "RMSE EKF  : " << std::sqrt(ekf_err  / N) << "\n";
  std::cout << "RMSE IEKF : " << std::sqrt(iekf_err / N) << "\n";
  return 0;
}
