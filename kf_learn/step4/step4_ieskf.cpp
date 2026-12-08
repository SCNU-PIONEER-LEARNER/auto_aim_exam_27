// 第 4 步：误差状态 EKF（IESKF）最小例子
//
// 状态：一个角度 theta（在圆周上，不是直线上的数）
// 观测：直接测 theta
//
// 对比两个滤波器：
//   NaiveEkf : 把角度当普通数字，直接加减（不做 wrap）
//   Ieskf    : 名义状态 + 误差状态，用 wrap 做 ⊞ / ⊟
//
// 编译：
//   g++ -O2 step4_ieskf.cpp -o step4
// 运行：
//   ./step4

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>

namespace
{
constexpr double kPi = 3.14159265358979323846;

// 把角度折到 (-pi, pi]
double wrap(double a)
{
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}
}  // namespace

// ============================================================
// 版本 1：把角度当普通数字（错误示范）
// ============================================================
class NaiveEkf
{
public:
  NaiveEkf(double q, double r) : q_(q), r_(r) {}

  void predict(double omega, double dt)
  {
    theta_ += omega * dt;     // 直接加，不 wrap
    P_ += q_;
  }

  void update(double z)
  {
    const double y = z - theta_;        // 残差：直接减，不 wrap
    const double S = P_ + r_;
    const double K = P_ / S;

    theta_ += K * y;
    P_ = (1.0 - K) * P_;
  }

  double theta() const { return theta_; }

private:
  double theta_{0.0};
  double P_{1.0};
  double q_, r_;
};

// ============================================================
// 版本 2：误差状态 EKF（IESKF）
// ============================================================
class Ieskf
{
public:
  Ieskf(double q, double r, int max_iter = 3) : q_(q), r_(r), max_iter_(max_iter) {}

  void predict(double omega, double dt)
  {
    // 名义状态在流形上推进：theta = wrap(theta + omega*dt)
    theta_nom_ = wrap(theta_nom_ + omega * dt);
    // 误差状态的协方差传播（这里是简单加法模型）
    P_ += q_;
  }

  void update(double z)
  {
    // 误差状态每次都从 0 开始
    double delta = 0.0;
    double K = 0.0;

    for (int i = 0; i < max_iter_; ++i) {
      // 1) 当前估计 = 名义 ⊞ 误差；在流形上算，必须 wrap
      const double h = wrap(theta_nom_ + delta);

      // 2) 残差：z ⊟ h，并且把"已走的 delta"补回去（和第 3 步同一个道理）
      const double resid = wrap(z - h + delta);

      // 3) 增益：H = 1（本例观测直接是角度，雅可比为 1）
      const double S = P_ + r_;
      K = P_ / S;

      // 4) 新的误差估计
      const double delta_new = K * resid;
      const double step = std::fabs(delta_new - delta);
      delta = delta_new;

      if (step < 1e-12) {
        break;
      }
    }

    // 5) 把误差"吸收"进名义状态，然后误差归零
    theta_nom_ = wrap(theta_nom_ + delta);
    // 6) 协方差只在收敛后更新一次
    P_ = (1.0 - K) * P_;
    // delta 不保存 —— 下次进来又是 0
  }

  double theta() const { return theta_nom_; }

private:
  double theta_nom_{0.0};   // 名义状态
  double P_{1.0};           // 误差状态的协方差
  double q_, r_;
  int max_iter_;
};

// ============================================================
int main()
{
  const double dt = 0.1;
  const double omega = 0.5;      // 匀速转动
  const int    N = 200;
  const double q = 0.001;
  const double r = 0.01;
  const double sigma = std::sqrt(r);

  double true_theta = 0.0;

  NaiveEkf naive(q, r);
  Ieskf    ieskf(q, r);

  std::mt19937 gen(7);
  std::normal_distribution<double> noise(0.0, sigma);

  double naive_sq = 0.0, ieskf_sq = 0.0;
  double naive_max = 0.0, ieskf_max = 0.0;

  std::cout << std::fixed << std::setprecision(4);

  for (int k = 0; k < N; ++k) {
    true_theta = wrap(true_theta + omega * dt);
    const double z = wrap(true_theta + noise(gen));

    naive.predict(omega, dt);
    naive.update(z);

    ieskf.predict(omega, dt);
    ieskf.update(z);

    const double e_naive = wrap(naive.theta() - true_theta);
    const double e_ieskf = wrap(ieskf.theta() - true_theta);

    naive_sq += e_naive * e_naive;
    ieskf_sq += e_ieskf * e_ieskf;
    naive_max = std::max(naive_max, std::fabs(e_naive));
    ieskf_max = std::max(ieskf_max, std::fabs(e_ieskf));

    // 只打印跨越 +pi 附近的几帧
    if (k >= 60 && k <= 68) {
      std::cout << "k=" << k
                << "  真值=" << true_theta
                << "  测量=" << z
                << "  naive=" << naive.theta()
                << "  ieskf=" << ieskf.theta()
                << "\n";
    }
  }

  std::cout << "\nRMSE  naive = " << std::sqrt(naive_sq / N) << "\n";
  std::cout << "RMSE  ieskf = " << std::sqrt(ieskf_sq / N) << "\n";
  std::cout << "MAX   naive = " << naive_max << "\n";
  std::cout << "MAX   ieskf = " << ieskf_max << "\n";
  return 0;
}
