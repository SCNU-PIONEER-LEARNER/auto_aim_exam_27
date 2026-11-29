// 第 1 步：一维匀速模型 EKF
// 状态 x = [位置 p, 速度 v]
//
// 编译：
//   g++ -O2 -I/usr/include/eigen3 step1_ekf.cpp -o step1
// 运行：
//   ./step1

#include <Eigen/Dense>
#include <cmath>
#include <iostream>
#include <random>

int main()
{
  const double dt = 0.1;     // 采样周期
  const int    N  = 200;     // 步数

  // ---------- 真值（仿真用，实际系统里没有） ----------
  double true_p = 0.0;
  const double true_v = 1.0;

  // ---------- 滤波器状态 ----------
  Eigen::Vector2d x;              // [p, v]
  x << 0.0, 0.0;                  // 初始猜测

  Eigen::Matrix2d P;              // 状态协方差（"我有多不确定"）
  P << 1.0, 0.0,
       0.0, 1.0;                  // 一开始完全不确定

  // ---------- 模型矩阵 ----------
  Eigen::Matrix2d F;              // 状态转移：p' = p + v*dt, v' = v
  F << 1.0, dt,
       0.0, 1.0;

  Eigen::Matrix2d Q;              // 过程噪声：模型不准的部分
  Q << 0.001, 0.0,
       0.0, 0.001;

  Eigen::RowVector2d H;           // 观测矩阵：只测位置
  H << 1.0, 0.0;

  Eigen::Matrix<double, 1, 1> R;  // 观测噪声
  R << 0.1;

  // ---------- 测量噪声模拟 ----------
  std::mt19937 gen(42);
  std::normal_distribution<double> noise(0.0, std::sqrt(R(0, 0)));

  double raw_err = 0.0;   // 只用测量值的误差
  double ekf_err = 0.0;   // 滤波后的误差

  Eigen::Matrix2d I = Eigen::Matrix2d::Identity();

  for (int k = 0; k < N; ++k) {
    // ===== 真值推进 =====
    true_p += true_v * dt;

    // ===== 得到测量 =====
    const double z = true_p + noise(gen);

    // ===== 1. 预测 =====
    x = F * x;
    P = F * P * F.transpose() + Q;

    // ===== 2. 计算卡尔曼增益 =====
    const double y = z - (H * x);                                    // 新息（标量）
    const Eigen::Matrix<double, 1, 1> S = H * P * H.transpose() + R;  // 新息协方差
    const Eigen::Vector2d K = P * H.transpose() * S.inverse();        // 增益

    // ===== 3. 更新 =====
    x = x + K * y;
    P = (I - K * H) * P;

    raw_err += (z - true_p) * (z - true_p);
    ekf_err += (x(0) - true_p) * (x(0) - true_p);

    if (k % 20 == 0) {
      std::cout << "k=" << k
                << "  真值 p=" << true_p
                << "  测量 z=" << z
                << "  估计 p=" << x(0)
                << "  估计 v=" << x(1)
                << "\n";
    }
  }

  std::cout << "\nRMSE 测量 : " << std::sqrt(raw_err / N) << "\n";
  std::cout << "RMSE 滤波 : " << std::sqrt(ekf_err / N) << "\n";
  return 0;
}
