#ifndef KF_LEARN__IKALMAN_FILTER_HPP_
#define KF_LEARN__IKALMAN_FILTER_HPP_

// 滤波器接口：调用方（节点、业务代码）只依赖这个
class IKalmanFilter
{
public:
  virtual ~IKalmanFilter() = default;

  // 时间更新：用控制量往前推一步
  virtual void predict(double omega, double dt) = 0;

  // 量测更新：用观测修正
  virtual void update(double z) = 0;

  // 读当前估计
  virtual double state() const = 0;
};

#endif  // KF_LEARN__IKALMAN_FILTER_HPP_
