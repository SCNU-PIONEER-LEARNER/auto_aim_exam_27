# 培训任务回答：EKF / IEKF / IESKF 的可替换架构

## 问题

> IEKF 的滤波效果显著优于 EKF，但 EKF 的代码又有一些目标要用。
> 如何修改架构，使得两种滤波器可以随意替换？
> 如果再加入 IESKF，你的架构还能轻松替换吗？

## 结论

**能。因为 EKF / IEKF / ESKF / IESKF 不是四种算法，而是同一套公式的两组参数。**

```
EKF   = 流形（欧氏）  + 迭代 1 次
IEKF  = 流形（欧氏）  + 迭代 N 次
ESKF  = 流形（角度/旋转）+ 迭代 1 次
IESKF = 流形（角度/旋转）+ 迭代 N 次
```

实现上就是**一个类**：

```cpp
IteratedFilter(manifold, measurement_model, process_noise, max_iter);
```

## 一、变化点分析

| 滤波器的差异 | 属于哪一类 | 抽成什么 |
|---|---|---|
| 线性化做几次（1 次 / N 次） | 参数 | `max_iter` |
| 状态能不能直接加（位置能，角度/四元数不能） | 行为 | `Manifold::boxplus / boxminus` |
| 观测方程怎么算、雅可比怎么求 | 行为 | `MeasurementModel::predict / jacobian` |
| 预测、协方差、增益、S 的公式 | **完全不变** | 留在 `IteratedFilter` 里 |

**四行核心公式永不变**：

```
P⁻ = F P Fᵀ + Q
S  = H P⁻ Hᵀ + R
K  = P⁻ Hᵀ S⁻¹
P  = (I − K H) P⁻
```

## 二、架构

```
        IKalmanFilter          ← 业务代码只依赖它
             │
        IteratedFilter         ← 唯一实现（模板方法）
        ├── Manifold           （策略）欧氏 / 角度 / SO(3)
        ├── MeasurementModel   （策略）相机 / IMU / 雷达
        └── max_iter           （参数）1 = 不迭代，N = 迭代
```

调用方：

```cpp
std::unique_ptr<IKalmanFilter> filter = makeFilter(FilterType::Ieskf, q, r);
filter->predict(omega, dt);
filter->update(z);
```

**业务代码里没有 `EKF` / `IEKF` 这些名字，也没有矩阵。**

## 三、两种替换方式

**① 编译期替换**（性能好，零开销）

```cpp
std::unique_ptr<IKalmanFilter> filter = makeFilter(FilterType::Iekf, q, r);
```

**② 运行期替换**（参数配置，不改代码）

```cpp
const auto type = declare_parameter<std::string>("filter_type", "iekf");
filter_ = makeFilter(toFilterType(type), q, r);
```

两种都只改**一行**。

## 四、加 IESKF 要改哪里

| 位置 | 改动 |
|---|---|
| `IKalmanFilter` | 0 行 |
| `IteratedFilter` | 0 行 |
| `EKF` / `IEKF` 的代码 | 0 行 |
| 新增 | `Manifold` 的一个实现（角度 / SO3） |
| 工厂 | 1 个 `case` |

**结论：加第三种滤波器，不需要碰任何已有滤波器的逻辑。**

## 五、边界：什么情况下这个架构不够

如果新滤波器不是"同一套公式换个参数"，而是**换了一套求解范式**，接口仍然成立，但需要新增实现类：

| 新算法 | 能否用 `IteratedFilter` 表达 | 处理方式 |
|---|---|---|
| UKF（无迹） | ❌ 不做雅可比线性化 | 新增 `UkfFilter : IKalmanFilter` |
| 粒子滤波 | ❌ 非高斯 | 新增 `ParticleFilter : IKalmanFilter` |
| 误差状态 + 迭代 | ✅ | 参数组合 |
| 不同观测模型 | ✅ | 新增 `MeasurementModel` |

**关键：接口（`IKalmanFilter`）不用动，调用方不用动。** 这才是"随意替换"的真正含义。

## 六、验证

`step5` 用同一份数据跑四种滤波器：

| 滤波器 | 现象 |
|---|---|
| EKF / IEKF（欧氏流形） | 角度跨 ±π 时会崩，RMSE 大 |
| ESKF / IESKF（角度流形） | 平稳，RMSE 小 |

同一段代码、同一份数据，只改工厂里的一个枚举值。

## 七、一句话总结

> **把"变的东西"（迭代次数、流形、观测模型）抽成参数和策略，把"不变的东西"（四行卡尔曼公式）留在骨架里。**
> 于是 EKF / IEKF / ESKF / IESKF 只是同一个类的四个预设，加第五个只需要加一个枚举值。
