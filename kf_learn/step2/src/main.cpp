#include <cmath>
#include <iostream>
#include <memory>
#include <random>

#include "ikalman_filter.hpp"
#include "ekf.hpp"

int main()
{
  const double dt = 0.1;
  const int    N  = 200;

  double true_p = 0.0;
  const double true_v = 1.0;

  // 只认识接口
  std::unique_ptr<IKalmanFilter> filter = std::make_unique<Ekf>(dt, 0.001, 0.1);

  std::mt19937 gen(42);
  std::normal_distribution<double> noise(0.0, std::sqrt(0.1));

  double raw_err = 0.0;
  double ekf_err = 0.0;

  for (int k = 0; k < N; ++k) {
    true_p += true_v * dt;
    const double z = true_p + noise(gen);

    filter->predict();
    filter->update(z);

    raw_err += (z - true_p) * (z - true_p);
    ekf_err += (filter->state()(0) - true_p) * (filter->state()(0) - true_p);

    if (k % 20 == 0) {
      std::cout << "k=" << k
                << "  真值 p=" << true_p
                << "  测量 z=" << z
                << "  估计 p=" << filter->state()(0)
                << "  估计 v=" << filter->state()(1)
                << "\n";
    }
  }

  std::cout << "\nRMSE 测量 : " << std::sqrt(raw_err / N) << "\n";
  std::cout << "RMSE 滤波 : " << std::sqrt(ekf_err / N) << "\n";
  return 0;
}
