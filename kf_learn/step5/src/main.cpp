// 第 5 步：四种滤波器用同一份数据对比
//
// 只有工厂知道"有哪些滤波器"，main 只认 IKalmanFilter。

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "filter_factory.hpp"
#include "ikalman_filter.hpp"
#include "manifold.hpp"
#include "measurement_model.hpp"

int main()
{
  const double dt = 0.1;
  const double omega = 0.5;
  const int N = 400;
  const double q = 0.001;
  const double r = 0.01;
  const double sigma = std::sqrt(r);

  // ---- 生成一次数据，所有滤波器共用 ----
  std::vector<double> z_list;
  std::vector<double> truth_list;
  {
    double theta = 0.0;
    std::mt19937 gen(7);
    std::normal_distribution<double> noise(0.0, sigma);
    SineMeasurementModel model(r);

    for (int k = 0; k < N; ++k) {
      theta = kf_learn::wrap(theta + omega * dt);
      truth_list.push_back(theta);
      z_list.push_back(kf_learn::wrap(model.predict(theta) + noise(gen)));
    }
  }

  struct Case
  {
    const char * name;
    FilterType type;
  };

  const std::vector<Case> cases = {
    {"EKF", FilterType::Ekf},
    {"IEKF", FilterType::Iekf},
    {"ESKF", FilterType::Eskf},
    {"IESKF", FilterType::Ieskf},
  };

  std::cout << std::fixed << std::setprecision(4);

  for (const auto & c : cases) {
    std::unique_ptr<IKalmanFilter> filter = makeFilter(c.type, q, r, 5);

    double sq = 0.0;
    double max_err = 0.0;

    for (int k = 0; k < N; ++k) {
      filter->predict(omega, dt);
      filter->update(z_list[k]);

      const double err = kf_learn::wrap(filter->state() - truth_list[k]);
      sq += err * err;
      max_err = std::max(max_err, std::fabs(err));
    }

    std::cout << std::left << std::setw(6) << c.name
              << "  RMSE = " << std::setw(8) << std::sqrt(sq / N)
              << "  MAX = " << std::setw(8) << max_err
              << "\n";
  }

  return 0;
}
