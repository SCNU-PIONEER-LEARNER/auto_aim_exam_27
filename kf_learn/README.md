# kf_learn — 卡尔曼滤波从原理到架构

一个从「公式」走到「可替换架构」的练习仓库。每一层都比上一层多解决一个问题。

## 依赖

```bash
sudo apt install libeigen3-dev cmake g++ -y
```

## 学习路线

| 目录 | 内容 | 解决的问题 |
|---|---|---|
| `step1_ekf.cpp` | 单文件 EKF（一维匀速模型） | 预测/更新怎么写 |
| `step2/` | 抽出 `IKalmanFilter` 接口 + `Ekf` 实现 | 为什么要接口 |
| `step3/` | `Iekf`（迭代更新） | 迭代为什么更好 |
| `step4/` | 角度上的误差状态 EKF | 为什么状态不能直接加 |
| `step5/` | 四种滤波器 = 一个类 + 两个参数 | 架构怎么收口 |
| `step6/` | 动态维度 + 块索引 + 四种预设 | 高维/维度变化怎么处理 |

## 编译运行

### step1（单文件）

```bash
g++ -O2 -I/usr/include/eigen3 step1_ekf.cpp -o step1
./step1
```

### step2 / step3 / step5 / step6（CMake）

```bash
cd step6
cmake -S . -B build
cmake --build build -j
./build/step6
```

### step4（单文件，不需要 Eigen）

```bash
g++ -O2 step4/step4_ieskf.cpp -o step4/step4
./step4/step4
```

## 关键结论

```
EKF   = 欧氏流形 + 迭代 1 次
IEKF  = 欧氏流形 + 迭代 N 次
ESKF  = 带流形（角度/四元数）+ 迭代 1 次
IESKF = 带流形 + 迭代 N 次
```

四种滤波器不是四份代码，而是**同一个实现的两组参数**。

架构分层：

```
IKalmanFilter           调用方只依赖接口
  └── IteratedFilter    唯一实现（维度无关）
        ├── Manifold          状态怎么加（欧氏 / 角度 / SO3）
        ├── MotionModel       怎么运动（delta + F）
        └── MeasurementModel  怎么观测（h + Hlocal + 块索引 + R）
```

## 文档

- `step5/ANSWER.md`：架构说明（回答"如何让 EKF/IEKF/IESKF 随意替换"）
- `eskf_card.png`：ESKF / IESKF 运算步骤卡片
