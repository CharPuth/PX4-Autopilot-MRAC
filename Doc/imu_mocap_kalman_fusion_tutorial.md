# IMU + 动捕位置校正的卡尔曼融合保姆级教程

> 目标：在你的机器人实验中，用 **飞控 IMU 加速度做高频预测**，用 **动捕刚体位姿做低频校正**，实时估计较可靠的速度。
>
> 这份教程围绕你的实际坐标系关系来写：
>
> - `W`：动捕世界坐标系，实验室固定；
> - `R`：动捕刚体坐标系，固定在机器人上；
> - `I`：IMU 坐标系，固定在飞控/机器人上；
> - `B`：机体坐标系，固定在机器人上，`x_B` 指向机头，`z_B` 指向地面。

---

## 目录

1. [先说结论](#1-先说结论)
2. [你现在到底要估计什么速度](#2-你现在到底要估计什么速度)
3. [四个坐标系分别是什么](#3-四个坐标系分别是什么)
4. [最重要的旋转约定](#4-最重要的旋转约定)
5. [坐标系关系怎么写成代码](#5-坐标系关系怎么写成代码)
6. [IMU 加速度为什么不能直接积分](#6-imu-加速度为什么不能直接积分)
7. [本教程使用的 EKF 状态](#7-本教程使用的-ekf-状态)
8. [预测模型：IMU 加速度推进位置和速度](#8-预测模型imu-加速度推进位置和速度)
9. [校正模型：用动捕位置拉回状态](#9-校正模型用动捕位置拉回状态)
10. [完整 C++ 代码](#10-完整-c-代码)
11. [如何在工程里调用](#11-如何在工程里调用)
12. [时间同步怎么处理](#12-时间同步怎么处理)
13. [坐标系正确性检验](#13-坐标系正确性检验)
14. [参数怎么调](#14-参数怎么调)
15. [最终速度怎么输出](#15-最终速度怎么输出)
16. [完整实验推进流程](#16-完整实验推进流程)
17. [常见故障排查表](#17-常见故障排查表)
18. [最小可运行文件结构](#18-最小可运行文件结构)

---

# 1. 先说结论

你要实现的是这个流程：

```text
IMU 高频数据：
    acc_I, gyro_I, t_imu
        ↓
    把 acc_I 转到动捕世界系 W，并补偿重力
        ↓
    EKF predict：预测 IMU 原点的位置和速度

动捕低频数据：
    p_WR, q_WR, t_mocap
        ↓
    EKF update：用动捕刚体原点位置校正状态

最终输出：
    v_WI：IMU 原点在动捕世界系下的速度
```

但你有一个关键问题：

```text
动捕刚体原点 R 和 IMU 原点 I 不在同一个点。
```

所以不能直接把动捕位置当作 IMU 位置用。

正确处理方式是：

```text
滤波器状态估计 IMU 原点 I 的位置和速度；
动捕观测的是刚体原点 R 的位置；
二者之间用杆臂 r_RI_R 连接。
```

核心公式只有两条：

\[
p_I^W = p_R^W + R_{WR} r_{RI}^R
\]

\[
a_I^W = R_{WI}(a_I-b_a)+g^W
\]

这两条写对，卡尔曼融合才有意义。

---

# 2. 你现在到底要估计什么速度

你最终可能关心三种速度。

## 2.1 IMU 原点速度

这是滤波器最自然输出的速度：

\[
v_I^W
\]

含义：

```text
IMU 原点 I 在动捕世界系 W 下的速度。
```

代码中记为：

```cpp
Eigen::Vector3d v_WI = ekf.velocity_WI();
```

这是最推荐先调通的速度。

---

## 2.2 动捕刚体原点速度

动捕系统直接给的是刚体原点 `R` 的位置。你可能希望得到 `R` 点的速度：

\[
v_R^W
\]

因为 `I` 和 `R` 不重合，机器人旋转时二者速度不同。

关系是：

\[
v_I^W = v_R^W + R_{WR}(\omega_R \times r_{RI}^R)
\]

所以：

\[
v_R^W = v_I^W - R_{WR}(\omega_R \times r_{RI}^R)
\]

代码中用：

```cpp
Eigen::Vector3d v_WR = ekf.velocity_WR(gyro_I, q_WR);
```

---

## 2.3 机体系速度

如果你想把世界系速度转到机体系，比如得到：

```text
机器人前进方向速度
机器人右向速度
机器人向下速度
```

那就要算：

\[
v^B = R_{BW} v^W = R_{WB}^T v^W
\]

如果动捕刚体坐标系 `R` 就是机体坐标系 `B`，那么：

```cpp
Eigen::Vector3d v_R = R_WR.transpose() * v_W;
```

如果 `R` 和 `B` 不同，还需要一个固定旋转外参。

---

# 3. 四个坐标系分别是什么

## 3.1 动捕世界坐标系 `W`

这是实验室固定坐标系，不随机器人运动。

你图里动捕世界坐标系大致是：

```text
z_W：向上
x_W、y_W：由动捕系统定义
```

如果 `z_W` 向上，那么世界系重力是：

\[
g^W = [0, 0, -9.80665]^T
\]

代码：

```cpp
Eigen::Vector3d gravity_W(0.0, 0.0, -9.80665);
```

如果你实际动捕世界系 `z_W` 向下，那么重力符号要改成：

```cpp
Eigen::Vector3d gravity_W(0.0, 0.0, 9.80665);
```

这件事必须用静止重力检查确认，不能靠猜。

---

## 3.2 动捕刚体坐标系 `R`

这是动捕软件给机器人刚体定义的坐标系，固定在机器人上。

动捕通常输出：

```text
p_WR：R 原点在 W 系下的位置
q_WR：R 到 W 的姿态四元数
```

也就是：

\[
v_W = R_{WR} v_R
\]

代码中用：

```cpp
Eigen::Vector3d p_WR;       // 刚体原点 R 在世界系 W 下的位置
Eigen::Quaterniond q_WR;    // v_W = q_WR * v_R
```

---

## 3.3 IMU 坐标系 `I`

这是飞控 IMU 的坐标系，固定在飞控板上。

IMU 输出：

```text
acc_I：加速度计读数，表达在 I 系
 gyro_I：陀螺仪角速度，表达在 I 系
```

注意：

```text
IMU 加速度一般不是世界系加速度。
IMU 加速度一般也不是已经去重力的线加速度。
```

多数 IMU 的加速度计读数是 specific force。静止时模长约为 `9.81 m/s²`。

---

## 3.4 机体坐标系 `B`

你定义机体坐标系：

```text
x_B：指向机头
z_B：指向地面
```

为了保证右手系，必须有：

```text
y_B：指向机器人右侧
```

这就是常见飞控机体系：

```text
B = FRD
F：Forward，前
R：Right，右
D：Down，下
```

如果你把 `y_B` 定义成左侧，同时 `x_B` 向前、`z_B` 向下，那就是左手系，旋转矩阵会出问题。

---

# 4. 最重要的旋转约定

本文所有旋转矩阵统一使用这个约定：

\[
v_A = R_{AB} v_B
\]

意思是：

```text
R_AB：把 B 坐标系下的向量转换到 A 坐标系下。
```

例子：

\[
v_W = R_{WI} v_I
\]

意思是：

```text
R_WI：把 IMU 坐标系 I 下的向量转换到动捕世界系 W 下。
```

四元数也采用同样约定：

```cpp
Eigen::Vector3d v_W = q_WI * v_I;
```

如果你某个四元数方向反了，就要取逆：

```cpp
q_WI = q_IW.conjugate();
```

---

# 5. 坐标系关系怎么写成代码

## 5.1 从动捕刚体坐标系到 IMU 坐标系

你之前说：

```text
动捕刚体坐标系和 IMU 坐标系只存在平移关系，没有旋转关系。
```

如果这是真的，那么：

\[
R_{RI}=I
\]

代码：

```cpp
Eigen::Matrix3d R_RI = Eigen::Matrix3d::Identity();
```

这里 `R_RI` 的含义是：

```text
v_R = R_RI * v_I
```

也就是把 `I` 系向量转到 `R` 系。

但是，从你的手绘图看，`R`、`I`、`B` 的轴方向不一定完全一致。所以不要直接相信“只有平移”。你必须做后面的检查。

---

## 5.2 如果 R 和 I 不同向，怎么写 R_RI

不要凭感觉写四元数。

正确方法是：

```text
R_RI 的第 1 列 = IMU 的 x 轴在 R 系下的表达
R_RI 的第 2 列 = IMU 的 y 轴在 R 系下的表达
R_RI 的第 3 列 = IMU 的 z 轴在 R 系下的表达
```

代码模板：

```cpp
Eigen::Matrix3d R_RI;

R_RI.col(0) = x_I_axis_expressed_in_R;
R_RI.col(1) = y_I_axis_expressed_in_R;
R_RI.col(2) = z_I_axis_expressed_in_R;
```

例如，如果最终确认：

```text
x_I = -x_R
y_I = -y_R
z_I =  z_R
```

那么：

```cpp
Eigen::Matrix3d R_RI;
R_RI << -1.0,  0.0, 0.0,
         0.0, -1.0, 0.0,
         0.0,  0.0, 1.0;
```

写完必须检查：

```cpp
std::cout << "det(R_RI) = " << R_RI.determinant() << std::endl;
std::cout << "orthogonal error = "
          << (R_RI.transpose() * R_RI - Eigen::Matrix3d::Identity()).norm()
          << std::endl;
```

必须满足：

```text
det(R_RI) ≈ +1
orthogonal error ≈ 0
```

如果 `det(R_RI) ≈ -1`，说明你写成了左手系。

---

## 5.3 如何得到 R_WI

动捕给的是：

```text
R_WR：动捕刚体坐标系 R -> 动捕世界坐标系 W
```

你自己定义的是：

```text
R_RI：IMU 坐标系 I -> 动捕刚体坐标系 R
```

所以：

\[
R_{WI} = R_{WR} R_{RI}
\]

代码：

```cpp
Eigen::Matrix3d R_WR = q_WR.normalized().toRotationMatrix();
Eigen::Matrix3d R_WI = R_WR * R_RI;
```

这一步非常关键。

IMU 加速度转世界系、陀螺仪转世界系，都依赖它。

---

## 5.4 杆臂 r_RI_R 是什么

定义：

\[
r_{RI}^R
\]

含义：

```text
从动捕刚体原点 R 指向 IMU 原点 I 的向量，表达在 R 坐标系下。
```

注意这个方向：

```text
是 R -> I
不是 I -> R
```

如果 IMU 在动捕刚体原点前方 5 cm，右方 2 cm，下方 1 cm，并且 `R` 坐标系就是机体系 `B = FRD`，那么：

```cpp
Eigen::Vector3d r_RI_R(0.05, 0.02, 0.01);  // 单位 m
```

如果你测不准，先粗测即可，例如误差几厘米没关系。后面可以让 EKF 在线微调。

---

## 5.5 动捕刚体原点位置转换成 IMU 原点位置

动捕给：

```text
p_WR：R 原点在 W 系下的位置
```

但滤波器估计：

```text
p_WI：I 原点在 W 系下的位置
```

二者关系：

\[
p_I^W = p_R^W + R_{WR} r_{RI}^R
\]

代码：

```cpp
Eigen::Vector3d p_WI = p_WR + R_WR * r_RI_R;
```

如果你把这一步漏掉，机器人一旋转，速度就会明显错。

---

# 6. IMU 加速度为什么不能直接积分

你可能会想：

```text
速度 = 加速度积分
```

数学上没错，但工程上不能直接这么做。

因为 IMU 加速度有这些问题：

```text
1. 加速度计零偏
2. 重力混在加速度计读数里
3. 姿态误差会导致重力补偿错误
4. 高频振动和噪声
5. 积分会把小误差累积成大漂移
```

所以正确做法是：

```text
IMU 只负责短时间预测；
动捕位置负责长期校正漂移。
```

这就是卡尔曼融合的意义。

---

# 7. 本教程使用的 EKF 状态

我们使用 12 维状态：

\[
x =
\begin{bmatrix}
p_I^W \\
v_I^W \\
b_a^I \\
r_{RI}^R
\end{bmatrix}
\]

展开：

```text
x[0:2]   p_WI      IMU 原点在 W 系下的位置
x[3:5]   v_WI      IMU 原点在 W 系下的速度
x[6:8]   b_a_I     加速度计零偏，表达在 I 系
x[9:11]  r_RI_R    从 R 原点到 I 原点的杆臂，表达在 R 系
```

为什么把杆臂也放进状态？

因为你说：

```text
IMU 和动捕刚体原点之间的平移距离无法精确测量。
```

所以让滤波器在有足够旋转激励时微调它。

但是要注意：

```text
如果机器人几乎不旋转，杆臂不容易被估准。
```

这时可以先把杆臂固定为手工测量值。

---

# 8. 预测模型：IMU 加速度推进位置和速度

每来一帧 IMU 数据，做一次 predict。

输入：

```text
t_imu     当前 IMU 时间戳
acc_I     IMU 加速度计读数，I 系，m/s²
q_WR      当前时刻动捕刚体姿态，R -> W
```

先算：

\[
R_{WI} = R_{WR}R_{RI}
\]

再算世界系线加速度：

\[
a_I^W = R_{WI}(a_I-b_a)+g^W
\]

然后推进：

\[
p_I^W \leftarrow p_I^W + v_I^W \Delta t + \frac{1}{2}a_I^W\Delta t^2
\]

\[
v_I^W \leftarrow v_I^W + a_I^W\Delta t
\]

`b_a` 和 `r_RI_R` 理论上不变。

---

# 9. 校正模型：用动捕位置拉回状态

动捕观测的是：

```text
p_WR：动捕刚体原点 R 在世界系 W 下的位置
```

但状态里存的是：

```text
p_WI：IMU 原点 I 在世界系 W 下的位置
```

根据杆臂关系：

\[
p_R^W = p_I^W - R_{WR}r_{RI}^R
\]

所以观测函数：

\[
h(x) = p_I^W - R_{WR}r_{RI}^R
\]

残差：

\[
y = p_R^W - h(x)
\]

观测矩阵：

\[
H = [I \quad 0 \quad 0 \quad -R_{WR}]
\]

这就是代码里动捕 update 的核心。

---

# 10. 完整 C++ 代码

下面代码是一个完整头文件，可以直接复制使用。

文件名建议：

```text
ImuMocapLeverArmEkf.hpp
```

```cpp
#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iostream>

class ImuMocapLeverArmEkf {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using Vec3   = Eigen::Vector3d;
  using Mat3   = Eigen::Matrix3d;
  using Vec12  = Eigen::Matrix<double, 12, 1>;
  using Mat12  = Eigen::Matrix<double, 12, 12>;
  using Mat312 = Eigen::Matrix<double, 3, 12>;
  using Mat123 = Eigen::Matrix<double, 12, 3>;

  struct Options {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // 动捕世界系 W 下的重力。
    // 如果 W 系 z 轴向上，使用 [0, 0, -9.80665]
    Vec3 gravity_W = Vec3(0.0, 0.0, -9.80665);

    // IMU 加速度噪声标准差，单位 m/s^2。
    // 这个值不是单纯 IMU 手册噪声，而是包含振动、姿态误差、安装误差后的等效噪声。
    double sigma_acc = 1.5;

    // 加速度计零偏随机游走标准差，单位 (m/s^2)/sqrt(s)
    double sigma_acc_bias_rw = 0.02;

    // 杆臂随机游走标准差，单位 m/sqrt(s)。
    // 杆臂理论上是常量，所以一般设成 0。
    double sigma_lever_rw = 0.0;

    // 动捕位置测量标准差，单位 m。
    // 动捕毫米级不代表这里就能设 0.001，因为还存在姿态误差、杆臂误差、时间同步误差。
    double sigma_mocap_pos = 0.005;

    // 初始不确定度
    double init_pos_std   = 0.02;
    double init_vel_std   = 0.8;
    double init_bias_std  = 0.5;
    double init_lever_std = 0.05;

    // 如果 IMU 两帧时间间隔过大，内部会拆成多个小步积分，防止一次积分过粗。
    double max_predict_dt = 0.01;

    // 是否启用动捕异常值剔除
    bool use_mocap_gate = true;

    // 3 维卡方 99.9% 门限约为 16.27
    double mocap_gate_chi2 = 16.27;

    // 本简单实现不处理严重乱序数据。
    // 如果动捕数据比滤波器当前时间早太多，就拒绝更新。
    double out_of_sequence_tolerance = 1e-4;
  };

  explicit ImuMocapLeverArmEkf(const Options& opt = Options())
      : opt_(opt) {
    resetInternal();
  }

  // 设置 IMU 坐标系 I 到动捕刚体坐标系 R 的固定旋转。
  //
  // 含义：
  //   v_R = R_RI * v_I
  //
  // 如果 I 和 R 只有平移、没有旋转，则 R_RI = I。
  bool setRotation_RI(const Mat3& R_RI) {
    if (!isValidRotation(R_RI)) {
      return false;
    }
    R_RI_ = R_RI;
    return true;
  }

  bool initialized() const {
    return initialized_;
  }

  double time() const {
    return t_;
  }

  // 用第一帧动捕初始化滤波器。
  //
  // 参数：
  //   t0           初始时间，单位 s
  //   p_WR         动捕刚体原点 R 在 W 系下的位置
  //   q_WR_raw     R -> W 的四元数
  //   r_RI_R0      从 R 原点到 I 原点的杆臂初值，表达在 R 系
  //   v_WI0        IMU 原点初始速度，W 系
  //   accel_bias0  加速度计零偏初值，I 系
  void resetFromMocap(
      double t0,
      const Vec3& p_WR,
      const Eigen::Quaterniond& q_WR_raw,
      const Vec3& r_RI_R0,
      const Vec3& v_WI0 = Vec3::Zero(),
      const Vec3& accel_bias0 = Vec3::Zero()) {
    Eigen::Quaterniond q_WR = q_WR_raw.normalized();
    Mat3 R_WR = q_WR.toRotationMatrix();

    x_.setZero();

    // p_WI = p_WR + R_WR * r_RI_R
    x_.segment<3>(0) = p_WR + R_WR * r_RI_R0;

    // v_WI
    x_.segment<3>(3) = v_WI0;

    // 加速度计零偏，I 系
    x_.segment<3>(6) = accel_bias0;

    // 杆臂：R -> I，表达在 R 系
    x_.segment<3>(9) = r_RI_R0;

    P_.setZero();
    P_.block<3, 3>(0, 0) = sqr(opt_.init_pos_std)   * Mat3::Identity();
    P_.block<3, 3>(3, 3) = sqr(opt_.init_vel_std)   * Mat3::Identity();
    P_.block<3, 3>(6, 6) = sqr(opt_.init_bias_std)  * Mat3::Identity();
    P_.block<3, 3>(9, 9) = sqr(opt_.init_lever_std) * Mat3::Identity();

    t_ = t0;
    initialized_ = true;

    have_last_imu_ = false;
    last_acc_I_.setZero();
    last_q_WR_.setIdentity();

    last_mocap_residual_.setZero();
    last_mocap_chi2_ = 0.0;
  }

  // IMU 预测。
  //
  // 参数：
  //   t         IMU 时间戳，单位 s
  //   acc_I     IMU 加速度计读数，单位 m/s^2，表达在 I 系
  //   q_WR_raw  当前时刻动捕刚体姿态，R -> W
  //
  // 重要：
  //   q_WR_raw 应该和 t 尽量对齐。
  //   实际工程中，建议对动捕姿态按时间戳插值到 t_imu。
  bool predictImu(
      double t,
      const Vec3& acc_I,
      const Eigen::Quaterniond& q_WR_raw) {
    if (!initialized_) {
      return false;
    }

    if (!std::isfinite(t) ||
        !acc_I.allFinite() ||
        !q_WR_raw.coeffs().allFinite()) {
      return false;
    }

    Eigen::Quaterniond q_WR = q_WR_raw.normalized();

    if (t <= t_) {
      last_acc_I_ = acc_I;
      last_q_WR_ = q_WR;
      have_last_imu_ = true;
      return false;
    }

    double remaining_dt = t - t_;
    const double max_dt = std::max(1e-6, opt_.max_predict_dt);

    while (remaining_dt > max_dt) {
      predictStep(max_dt, acc_I, q_WR);
      t_ += max_dt;
      remaining_dt -= max_dt;
    }

    if (remaining_dt > 0.0) {
      predictStep(remaining_dt, acc_I, q_WR);
      t_ += remaining_dt;
    }

    last_acc_I_ = acc_I;
    last_q_WR_ = q_WR;
    have_last_imu_ = true;

    return true;
  }

  // 动捕位置校正。
  //
  // 参数：
  //   t_mocap   已经和 IMU 时间轴对齐后的动捕时间戳
  //   p_WR      动捕刚体原点 R 在 W 系下的位置
  //   q_WR_raw  R -> W 的四元数
  //
  // 观测模型：
  //   p_WR = p_WI - R_WR * r_RI_R
  bool updateMocapPose(
      double t_mocap,
      const Vec3& p_WR,
      const Eigen::Quaterniond& q_WR_raw) {
    if (!std::isfinite(t_mocap) ||
        !p_WR.allFinite() ||
        !q_WR_raw.coeffs().allFinite()) {
      return false;
    }

    Eigen::Quaterniond q_WR = q_WR_raw.normalized();

    if (!initialized_) {
      resetFromMocap(
          t_mocap,
          p_WR,
          q_WR,
          Vec3::Zero(),
          Vec3::Zero(),
          Vec3::Zero());
      return true;
    }

    // 如果动捕时间戳略超前于当前滤波器时刻，
    // 用最近一次 IMU 数据预测到动捕时刻。
    if (t_mocap > t_) {
      if (have_last_imu_) {
        predictImu(t_mocap, last_acc_I_, q_WR);
      } else {
        t_ = t_mocap;
      }
    }

    // 简单版本不处理明显延迟或乱序更新。
    if (t_mocap < t_ - opt_.out_of_sequence_tolerance) {
      return false;
    }

    return correctMocap(p_WR, q_WR);
  }

  // 输出：IMU 原点在 W 系下的位置
  Vec3 position_WI() const {
    return x_.segment<3>(0);
  }

  // 输出：IMU 原点在 W 系下的速度
  Vec3 velocity_WI() const {
    return x_.segment<3>(3);
  }

  // 输出：加速度计零偏，I 系
  Vec3 accelBias_I() const {
    return x_.segment<3>(6);
  }

  // 输出：从 R 原点到 I 原点的杆臂，R 系
  Vec3 leverArm_RI_R() const {
    return x_.segment<3>(9);
  }

  const Mat12& covariance() const {
    return P_;
  }

  // 最近一次动捕更新的位置残差。
  // 如果残差长期很大，优先怀疑坐标系、时间戳、杆臂。
  Vec3 lastMocapResidual() const {
    return last_mocap_residual_;
  }

  // 最近一次动捕更新的卡方值。
  // 经常超过 16.27 说明测量和预测明显不一致。
  double lastMocapChi2() const {
    return last_mocap_chi2_;
  }

  // 将 IMU 原点速度转换为动捕刚体原点速度。
  //
  // 输入：
  //   gyro_I    陀螺仪角速度，I 系，rad/s
  //   q_WR_raw  当前姿态，R -> W
  //
  // 输出：
  //   v_WR      R 原点在 W 系下的速度
  Vec3 velocity_WR(
      const Vec3& gyro_I,
      const Eigen::Quaterniond& q_WR_raw) const {
    Eigen::Quaterniond q_WR = q_WR_raw.normalized();
    Mat3 R_WR = q_WR.toRotationMatrix();

    // gyro_I 转到 R 系
    Vec3 omega_R = R_RI_ * gyro_I;
    Vec3 r_RI_R = x_.segment<3>(9);

    Vec3 v_WI = x_.segment<3>(3);

    // v_WR = v_WI - R_WR * (omega_R × r_RI_R)
    Vec3 v_WR = v_WI - R_WR * (omega_R.cross(r_RI_R));

    return v_WR;
  }

  // 将 IMU 原点速度转换为刚体上任意点 Q 的速度。
  //
  // 参数：
  //   r_RQ_R：从 R 原点指向目标点 Q，表达在 R 系
  //
  // 输出：
  //   v_WQ：目标点 Q 在 W 系下的速度
  Vec3 velocity_WQ(
      const Vec3& gyro_I,
      const Eigen::Quaterniond& q_WR_raw,
      const Vec3& r_RQ_R) const {
    Eigen::Quaterniond q_WR = q_WR_raw.normalized();
    Mat3 R_WR = q_WR.toRotationMatrix();

    Vec3 omega_R = R_RI_ * gyro_I;
    Vec3 r_RI_R = x_.segment<3>(9);

    // 从 IMU 原点 I 指向目标点 Q，表达在 R 系
    Vec3 r_IQ_R = r_RQ_R - r_RI_R;

    // v_WQ = v_WI + R_WR * (omega_R × r_IQ_R)
    return x_.segment<3>(3) + R_WR * (omega_R.cross(r_IQ_R));
  }

private:
  static double sqr(double x) {
    return x * x;
  }

  static bool isValidRotation(const Mat3& R) {
    const double det = R.determinant();
    const double ortho_err =
        (R.transpose() * R - Mat3::Identity()).norm();

    return std::isfinite(det) &&
           std::abs(det - 1.0) < 1e-5 &&
           ortho_err < 1e-5;
  }

  void resetInternal() {
    x_.setZero();
    P_.setIdentity();

    R_RI_.setIdentity();

    t_ = 0.0;
    initialized_ = false;

    have_last_imu_ = false;
    last_acc_I_.setZero();
    last_q_WR_.setIdentity();

    last_mocap_residual_.setZero();
    last_mocap_chi2_ = 0.0;
  }

  // 单步 IMU 预测
  void predictStep(
      double dt,
      const Vec3& acc_I,
      const Eigen::Quaterniond& q_WR) {
    Mat3 R_WR = q_WR.normalized().toRotationMatrix();

    // R_WI = R_WR * R_RI
    Mat3 R_WI = R_WR * R_RI_;

    Vec3 b_a = x_.segment<3>(6);

    // IMU 加速度转世界系，并补偿重力。
    // 如果 acc_I 是原始 accelerometer specific force，使用这个公式。
    Vec3 a_W = R_WI * (acc_I - b_a) + opt_.gravity_W;

    // 如果你的 IMU 输出已经是去重力后的线加速度，把上一行改成：
    // Vec3 a_W = R_WI * (acc_I - b_a);

    // 名义状态预测
    x_.segment<3>(0) +=
        x_.segment<3>(3) * dt + 0.5 * a_W * dt * dt;

    x_.segment<3>(3) += a_W * dt;

    // b_a 不变
    // r_RI_R 不变

    Mat12 F = Mat12::Identity();

    // p 对 v 的导数
    F.block<3, 3>(0, 3) = dt * Mat3::Identity();

    // p、v 对加速度计零偏的导数
    F.block<3, 3>(0, 6) = -0.5 * dt * dt * R_WI;
    F.block<3, 3>(3, 6) = -dt * R_WI;

    // 过程噪声
    Mat12 Q = Mat12::Zero();

    // 加速度噪声输入矩阵
    Mat123 G_acc;
    G_acc.setZero();

    G_acc.block<3, 3>(0, 0) = 0.5 * dt * dt * R_WI;
    G_acc.block<3, 3>(3, 0) = dt * R_WI;

    Q += sqr(opt_.sigma_acc) * G_acc * G_acc.transpose();

    // 加速度计零偏随机游走
    Q.block<3, 3>(6, 6) +=
        sqr(opt_.sigma_acc_bias_rw) * dt * Mat3::Identity();

    // 杆臂随机游走，通常为 0
    Q.block<3, 3>(9, 9) +=
        sqr(opt_.sigma_lever_rw) * dt * Mat3::Identity();

    P_ = F * P_ * F.transpose() + Q;
    symmetrize(P_);
  }

  // 动捕位置校正
  bool correctMocap(
      const Vec3& p_WR,
      const Eigen::Quaterniond& q_WR) {
    Mat3 R_WR = q_WR.normalized().toRotationMatrix();

    Vec3 p_WI = x_.segment<3>(0);
    Vec3 r_RI_R = x_.segment<3>(9);

    // 预测的动捕刚体原点位置：
    // h(x) = p_WI - R_WR * r_RI_R
    Vec3 z_hat = p_WI - R_WR * r_RI_R;

    // 残差：真实动捕位置 - 预测动捕位置
    Vec3 y = p_WR - z_hat;

    Mat312 H;
    H.setZero();

    // 对 p_WI 的导数
    H.block<3, 3>(0, 0) = Mat3::Identity();

    // 对 r_RI_R 的导数
    H.block<3, 3>(0, 9) = -R_WR;

    Mat3 R_meas =
        sqr(opt_.sigma_mocap_pos) * Mat3::Identity();

    Mat3 S = H * P_ * H.transpose() + R_meas;

    Eigen::LDLT<Mat3> ldlt(S);
    if (ldlt.info() != Eigen::Success) {
      return false;
    }

    Vec3 Sinv_y = ldlt.solve(y);
    double chi2 = y.dot(Sinv_y);

    last_mocap_residual_ = y;
    last_mocap_chi2_ = chi2;

    // 动捕异常值剔除
    if (opt_.use_mocap_gate && chi2 > opt_.mocap_gate_chi2) {
      return false;
    }

    // Kalman 增益
    Mat123 K =
        P_ * H.transpose() * ldlt.solve(Mat3::Identity());

    // 状态更新
    x_ += K * y;

    // Joseph form，数值更稳定
    Mat12 I = Mat12::Identity();
    Mat12 I_KH = I - K * H;

    P_ = I_KH * P_ * I_KH.transpose()
       + K * R_meas * K.transpose();

    symmetrize(P_);

    return true;
  }

  static void symmetrize(Mat12& M) {
    M = 0.5 * (M + M.transpose());
  }

private:
  Options opt_;

  // 状态：
  // x = [p_WI, v_WI, b_a_I, r_RI_R]
  Vec12 x_;
  Mat12 P_;

  // 固定旋转外参：
  // v_R = R_RI * v_I
  Mat3 R_RI_;

  double t_ = 0.0;
  bool initialized_ = false;

  bool have_last_imu_ = false;
  Vec3 last_acc_I_ = Vec3::Zero();
  Eigen::Quaterniond last_q_WR_ = Eigen::Quaterniond::Identity();

  Vec3 last_mocap_residual_ = Vec3::Zero();
  double last_mocap_chi2_ = 0.0;
};
```

---

# 11. 如何在工程里调用

## 11.1 初始化

```cpp
#include "ImuMocapLeverArmEkf.hpp"
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <iostream>

ImuMocapLeverArmEkf createEkf() {
  ImuMocapLeverArmEkf::Options opt;

  // 如果动捕世界系 z 轴向上
  opt.gravity_W = Eigen::Vector3d(0.0, 0.0, -9.80665);

  // 初始参数
  opt.sigma_acc = 1.5;
  opt.sigma_acc_bias_rw = 0.02;
  opt.sigma_lever_rw = 0.0;
  opt.sigma_mocap_pos = 0.005;

  opt.init_pos_std = 0.02;
  opt.init_vel_std = 0.8;
  opt.init_bias_std = 0.5;
  opt.init_lever_std = 0.05;

  ImuMocapLeverArmEkf ekf(opt);

  // 如果确认 IMU 系 I 和动捕刚体系 R 只有平移，没有旋转
  Eigen::Matrix3d R_RI = Eigen::Matrix3d::Identity();

  if (!ekf.setRotation_RI(R_RI)) {
    throw std::runtime_error("Invalid R_RI");
  }

  return ekf;
}
```

---

## 11.2 第一帧动捕初始化

```cpp
ImuMocapLeverArmEkf ekf = createEkf();

// 第一帧动捕数据
double t0 = t_mocap_first;
Eigen::Vector3d p_WR0 = first_mocap_position;
Eigen::Quaterniond q_WR0 = first_mocap_orientation;

// 杆臂初值：从 R 原点到 I 原点，表达在 R 系，单位 m
// 如果暂时测不准，先填粗略值。
Eigen::Vector3d r_RI_R0(0.0, 0.0, 0.0);

ekf.resetFromMocap(t0, p_WR0, q_WR0, r_RI_R0);
```

---

## 11.3 IMU 回调

每来一帧 IMU：

```cpp
void onImu(
    double t_imu,
    const Eigen::Vector3d& acc_I,
    const Eigen::Vector3d& gyro_I) {
  // 需要获得 t_imu 时刻的动捕姿态 q_WR。
  // 最简单可以先用最近一帧动捕姿态，但快速转动时会有误差。
  Eigen::Quaterniond q_WR_at_imu_time = getMocapOrientationAt(t_imu);

  ekf.predictImu(t_imu, acc_I, q_WR_at_imu_time);

  Eigen::Vector3d v_WI = ekf.velocity_WI();
}
```

这里 `getMocapOrientationAt(t_imu)` 应该做动捕姿态插值。

第一版如果还没写插值，可以先用最近的动捕姿态，但要知道这不是最终方案。

---

## 11.4 动捕回调

每来一帧动捕：

```cpp
void onMocap(
    double t_mocap,
    const Eigen::Vector3d& p_WR,
    const Eigen::Quaterniond& q_WR) {
  // 动捕时间戳对齐到 IMU 时间轴。
  // 第一版可以先设 tau = 0，但后面必须估计。
  double t_aligned = t_mocap + tau_mocap_to_imu;

  bool ok = ekf.updateMocapPose(t_aligned, p_WR, q_WR);

  if (!ok) {
    // 动捕更新失败可能是时间乱序、残差太大、数据非法。
    std::cout << "mocap update rejected" << std::endl;
  }

  std::cout << "mocap residual = "
            << ekf.lastMocapResidual().transpose()
            << " chi2 = " << ekf.lastMocapChi2()
            << std::endl;
}
```

---

## 11.5 动捕姿态插值

IMU 频率通常比动捕高，所以 IMU 预测时需要 `t_imu` 时刻的姿态。

四元数插值用 `slerp`：

```cpp
Eigen::Quaterniond interpolateQuaternion(
    const Eigen::Quaterniond& q0,
    const Eigen::Quaterniond& q1,
    double s) {
  return q0.normalized().slerp(s, q1.normalized()).normalized();
}
```

位置线性插值：

```cpp
Eigen::Vector3d interpolatePosition(
    const Eigen::Vector3d& p0,
    const Eigen::Vector3d& p1,
    double s) {
  return (1.0 - s) * p0 + s * p1;
}
```

其中：

```cpp
double s = (t - t0) / (t1 - t0);
```

---

# 12. 时间同步怎么处理

时间同步不是锦上添花，而是必须处理。

## 12.1 不能用接收时间代替采集时间

错误做法：

```text
电脑收到动捕数据的时间 = 动捕时间戳
```

正确做法：

```text
使用动捕系统给出的采集时间戳。
使用 IMU / 飞控数据自带的采集时间戳。
```

---

## 12.2 时间偏移定义

定义：

\[
t_{aligned} = t_{mocap} + \tau
\]

其中：

```text
tau_mocap_to_imu：动捕时间轴到 IMU 时间轴的偏移
```

代码：

```cpp
double t_aligned = t_mocap + tau_mocap_to_imu;
ekf.updateMocapPose(t_aligned, p_WR, q_WR);
```

---

## 12.3 时间不同步会造成什么后果

如果机器人速度为：

```text
v = 2 m/s
```

时间戳错了：

```text
Δt = 10 ms = 0.01 s
```

则位置误差约为：

\[
\Delta p \approx v \Delta t = 2 \times 0.01 = 0.02m
\]

也就是 2 cm。

动捕本身可能毫米级，但时间错了会直接变成厘米级误差。

---

## 12.4 第一版怎么做

第一版先这样：

```cpp
double tau_mocap_to_imu = 0.0;
```

先把坐标系和滤波器跑通。

然后再录数据估计时间偏移。

推荐动作：

```text
手持机器人做 10~20 秒明显往复运动；
包含前后、左右、上下加减速；
最好有一点旋转。
```

用两个信号做互相关：

```text
IMU 信号：||acc_I||
动捕信号：||a_mocap_W - g_W||
```

找相关性最大的位置，就是时间偏移。

---

# 13. 坐标系正确性检验

不要一上来调卡尔曼参数。先做下面四个检查。

---

## 13.1 检查旋转矩阵是否合法

对所有固定旋转矩阵，比如 `R_RI`，检查：

```cpp
std::cout << "det = " << R_RI.determinant() << std::endl;
std::cout << "orthogonal error = "
          << (R_RI.transpose() * R_RI - Eigen::Matrix3d::Identity()).norm()
          << std::endl;
```

合格标准：

```text
det ≈ +1
orthogonal error < 1e-5
```

不合格就不要继续。

---

## 13.2 静止重力检查

机器人静止不动时，计算：

```cpp
Eigen::Matrix3d R_WR = q_WR.normalized().toRotationMatrix();
Eigen::Matrix3d R_WI = R_WR * R_RI;

Eigen::Vector3d a_W_static =
    R_WI * acc_I + Eigen::Vector3d(0.0, 0.0, -9.80665);

std::cout << "a_W_static = " << a_W_static.transpose() << std::endl;
```

合格标准：

```text
|a_W_static| < 0.3 ~ 0.5 m/s²
```

如果结果接近：

```text
[0, 0, 19.6]
```

或者：

```text
[0, 0, -19.6]
```

通常是：

```text
1. 重力符号错；
2. IMU 加速度已经去重力；
3. q_WR 方向反了；
4. R_RI 写错了。
```

这一步不过，EKF 必然不可信。

---

## 13.3 单轴平移检查

让机器人尽量不转动，只沿动捕世界系 `+x_W` 方向移动。

看输出：

```cpp
Eigen::Vector3d v_WI = ekf.velocity_WI();
```

合格现象：

```text
v_WI.x() 明显为正
v_WI.y() 接近 0
v_WI.z() 接近 0
```

然后再测试：

```text
+y_W
+z_W
```

如果沿 `+x_W` 运动却主要出现在 `v_WI.y()`，说明坐标轴映射错了。

---

## 13.4 单轴转动检查

让机器人原地绕动捕世界系竖直轴转动。

计算角速度到世界系：

```cpp
Eigen::Vector3d omega_R = R_RI * gyro_I;
Eigen::Vector3d omega_W = R_WR * omega_R;

std::cout << "omega_W = " << omega_W.transpose() << std::endl;
```

如果你绕 `+z_W` 方向转动，则：

```text
omega_W.z() 应该为正
```

符号反了，优先检查：

```text
R_RI
q_WR 方向
IMU gyro 轴定义
```

---

# 14. 参数怎么调

第一版推荐参数：

```cpp
opt.sigma_acc = 1.5;
opt.sigma_acc_bias_rw = 0.02;
opt.sigma_mocap_pos = 0.005;
opt.init_vel_std = 0.8;
opt.init_bias_std = 0.5;
opt.init_lever_std = 0.05;
opt.sigma_lever_rw = 0.0;
```

## 14.1 参数含义

| 参数 | 含义 | 过大表现 | 过小表现 |
|---|---|---|---|
| `sigma_acc` | 对 IMU 加速度预测的不信任程度 | 速度更依赖动捕，可能响应慢 | 速度更依赖 IMU，可能抖和漂 |
| `sigma_acc_bias_rw` | 零偏允许变化的速度 | 零偏估计太活跃 | 零偏估计太死，漂移难消除 |
| `sigma_mocap_pos` | 动捕位置测量噪声 | 不太信动捕，校正慢 | 过度信动捕，残差易拒绝或速度抖 |
| `init_vel_std` | 初始速度不确定度 | 初期速度更容易被修正 | 初期速度收敛慢 |
| `init_bias_std` | 初始加速度零偏不确定度 | 零偏初期变化大 | 零偏初期难收敛 |
| `init_lever_std` | 杆臂初始不确定度 | 杆臂可被明显修正 | 杆臂基本固定 |

---

## 14.2 是否让 EKF 在线估计杆臂

如果你想让 EKF 估计杆臂：

```cpp
opt.init_lever_std = 0.03 ~ 0.10;
opt.sigma_lever_rw = 0.0;
```

如果你想固定杆臂：

```cpp
opt.init_lever_std = 1e-4;
opt.sigma_lever_rw = 0.0;
```

注意：杆臂能不能估好，取决于机器人有没有足够旋转激励。

几乎只平移时，杆臂不好估。

---

# 15. 最终速度怎么输出

## 15.1 输出 IMU 原点世界系速度

```cpp
Eigen::Vector3d v_WI = ekf.velocity_WI();
```

含义：

```text
IMU 原点 I 在动捕世界系 W 下的速度，单位 m/s。
```

这是最先使用、最先验证的速度。

---

## 15.2 输出动捕刚体原点速度

```cpp
Eigen::Vector3d v_WR = ekf.velocity_WR(gyro_I, q_WR);
```

含义：

```text
动捕刚体原点 R 在动捕世界系 W 下的速度，单位 m/s。
```

---

## 15.3 输出机器人某个目标点速度

如果你有目标点 `Q`，例如机器人质心，定义：

```text
r_RQ_R：从 R 原点到 Q 点，表达在 R 系
```

代码：

```cpp
Eigen::Vector3d r_RQ_R(0.0, 0.0, 0.0);  // 举例：Q 就是 R 原点
Eigen::Vector3d v_WQ = ekf.velocity_WQ(gyro_I, q_WR, r_RQ_R);
```

---

## 15.4 转到机体系速度

如果 `R` 就是机体坐标系 `B`，那么：

```cpp
Eigen::Matrix3d R_WR = q_WR.normalized().toRotationMatrix();
Eigen::Vector3d v_B = R_WR.transpose() * v_W;
```

如果 `R` 和 `B` 不一样，需要固定旋转 `R_RB`：

```text
v_R = R_RB * v_B
```

那么：

```cpp
Eigen::Matrix3d R_WB = R_WR * R_RB;
Eigen::Vector3d v_B = R_WB.transpose() * v_W;
```

---

# 16. 完整实验推进流程

不要一开始就实时跑。按下面步骤做。

---

## 阶段 1：只检查数据，不跑 EKF

确认：

```text
1. 动捕位置单位是 m，不是 mm。
2. IMU 加速度单位是 m/s²，不是 g。
3. IMU 角速度单位是 rad/s，不是 deg/s。
4. 四元数顺序正确，是 w,x,y,z 还是 x,y,z,w。
5. 时间戳单位正确，是 s，不是 us/ns。
```

典型错误：

```text
PX4 timestamp 是 us，你直接当 s 用。
Motive 输出 mm，你直接当 m 用。
四元数 w 和 x 写反。
角速度 deg/s 没转 rad/s。
```

---

## 阶段 2：检查坐标系

按顺序做：

```text
1. R_RI 合法性检查。
2. 静止重力检查。
3. 单轴平移检查。
4. 单轴转动检查。
```

任何一步不过，不要调卡尔曼参数。

---

## 阶段 3：离线跑 EKF

先录一段数据：

```text
IMU：acc、gyro、timestamp
动捕：p_WR、q_WR、timestamp
```

保存成 rosbag 或 csv。

离线处理：

```text
1. 按时间戳排序。
2. IMU 数据调用 predictImu。
3. 动捕数据调用 updateMocapPose。
4. 画 v_WI、p_WI、动捕残差。
```

先不要实时跑，因为实时系统还有延迟、乱序、线程调度问题。

---

## 阶段 4：估计时间偏移

动作：

```text
手持机器人做明显往复运动 10~20 秒。
```

估计：

```text
找 ||acc_I|| 和 ||a_mocap_W - g_W|| 的互相关峰值。
```

得到：

```cpp
double tau_mocap_to_imu = ...;
```

然后所有动捕更新时间都用：

```cpp
double t_aligned = t_mocap + tau_mocap_to_imu;
```

---

## 阶段 5：固定杆臂运行

先用尺子粗测杆臂：

```cpp
Eigen::Vector3d r_RI_R0(...);
```

如果暂时不想在线估计杆臂：

```cpp
opt.init_lever_std = 1e-4;
opt.sigma_lever_rw = 0.0;
```

先保证速度方向、大小、残差正常。

---

## 阶段 6：开启杆臂在线估计

如果固定杆臂能跑通，再让 EKF 微调杆臂：

```cpp
opt.init_lever_std = 0.03 ~ 0.10;
opt.sigma_lever_rw = 0.0;
```

标定动作要包含旋转：

```text
yaw 摆动
roll / pitch 摆动
平移 + 转动混合
```

如果机器人只能平面运动，竖直方向杆臂可能不好估。

---

## 阶段 7：实时运行

实时版本建议使用固定延迟队列：

```text
processing_delay = 20 ~ 40 ms
```

原因：动捕数据通常延迟到达。

简单逻辑：

```text
1. IMU 和动捕数据都先进队列。
2. 按采集时间戳排序。
3. 只处理早于 latest_time - processing_delay 的数据。
4. 这样可以避免动捕迟到导致乱序更新。
```

---

# 17. 常见故障排查表

| 现象 | 优先怀疑 |
|---|---|
| 静止时 `a_W_static` 接近 ±19.6 | 重力符号错，或 IMU 加速度已经去重力 |
| `det(R_RI) = -1` | 坐标轴写成左手系 |
| 沿 `+x_W` 平移，速度出现在 y | 坐标轴映射错 |
| 速度方向完全反 | 四元数方向反，或世界系方向理解反 |
| 静止速度持续漂移 | 加速度零偏、重力补偿、动捕更新没生效 |
| 动捕更新经常被拒绝 | 时间戳乱序、残差过大、`sigma_mocap_pos` 太小 |
| 杆臂估计成几十厘米甚至几米 | 时间同步错、R_RI 错、q_WR 错、单位错 |
| 速度很抖 | 太信 IMU 或太信动捕；检查 `sigma_acc` 和 `sigma_mocap_pos` |
| 速度响应太慢 | `sigma_acc` 可能太小，滤波器过度保守 |
| PlotJuggler 里速度不连续跳变 | 动捕跳点、时间戳乱序、异常值门限失效 |

---

# 18. 最小可运行文件结构

建议文件结构：

```text
imu_mocap_fusion/
├── CMakeLists.txt
├── main.cpp
└── ImuMocapLeverArmEkf.hpp
```

## 18.1 CMakeLists.txt

```cmake
cmake_minimum_required(VERSION 3.10)
project(imu_mocap_fusion)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

add_executable(kf_demo main.cpp)
target_link_libraries(kf_demo Eigen3::Eigen)
```

---

## 18.2 main.cpp 示例

```cpp
#include "ImuMocapLeverArmEkf.hpp"
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <iostream>

int main() {
  ImuMocapLeverArmEkf::Options opt;

  opt.gravity_W = Eigen::Vector3d(0.0, 0.0, -9.80665);
  opt.sigma_acc = 1.5;
  opt.sigma_acc_bias_rw = 0.02;
  opt.sigma_mocap_pos = 0.005;
  opt.init_vel_std = 0.8;
  opt.init_bias_std = 0.5;
  opt.init_lever_std = 0.05;

  ImuMocapLeverArmEkf ekf(opt);

  // 假设 I 和 R 同向，只有平移关系
  Eigen::Matrix3d R_RI = Eigen::Matrix3d::Identity();

  if (!ekf.setRotation_RI(R_RI)) {
    std::cerr << "Invalid R_RI" << std::endl;
    return -1;
  }

  // 第一帧动捕数据
  double t0 = 0.0;
  Eigen::Vector3d p_WR0(0.0, 0.0, 0.0);
  Eigen::Quaterniond q_WR0 = Eigen::Quaterniond::Identity();

  // 从 R 原点到 I 原点，表达在 R 系，单位 m
  Eigen::Vector3d r_RI_R0(0.0, 0.0, 0.0);

  ekf.resetFromMocap(t0, p_WR0, q_WR0, r_RI_R0);

  // 模拟一帧 IMU
  double t_imu = 0.005;
  Eigen::Vector3d acc_I(0.0, 0.0, 9.80665);
  Eigen::Vector3d gyro_I(0.0, 0.0, 0.0);

  Eigen::Quaterniond q_WR = Eigen::Quaterniond::Identity();

  ekf.predictImu(t_imu, acc_I, q_WR);

  // 模拟一帧动捕
  double t_mocap = 0.01;
  Eigen::Vector3d p_WR(0.0, 0.0, 0.0);

  ekf.updateMocapPose(t_mocap, p_WR, q_WR);

  std::cout << "v_WI = " << ekf.velocity_WI().transpose() << " m/s" << std::endl;
  std::cout << "r_RI_R = " << ekf.leverArm_RI_R().transpose() << " m" << std::endl;
  std::cout << "residual = " << ekf.lastMocapResidual().transpose() << " m" << std::endl;
  std::cout << "chi2 = " << ekf.lastMocapChi2() << std::endl;

  // 如果要动捕刚体原点速度
  Eigen::Vector3d v_WR = ekf.velocity_WR(gyro_I, q_WR);
  std::cout << "v_WR = " << v_WR.transpose() << " m/s" << std::endl;

  return 0;
}
```

---

# 19. 最终检查清单

真正上机器人前，逐项打勾。

```text
[ ] 动捕位置单位确认是 m
[ ] IMU 加速度单位确认是 m/s²
[ ] IMU 角速度单位确认是 rad/s
[ ] 四元数顺序确认正确
[ ] R_RI 的 det ≈ +1
[ ] R_RI 的正交误差接近 0
[ ] 静止重力检查通过
[ ] 单轴平移方向检查通过
[ ] 单轴转动方向检查通过
[ ] 动捕时间戳和 IMU 时间戳完成初步对齐
[ ] 动捕残差大部分时间在合理范围内
[ ] 静止速度接近 0
[ ] 速度积分和动捕位移大致一致
[ ] 杆臂估计值符合机器人实际尺寸
```

如果这些检查没有通过，不要相信输出速度。

---

# 20. 一句话总结

你要做的不是“把 IMU 和动捕数据直接塞进卡尔曼滤波器”。

你真正要做的是：

```text
先把所有量放到正确的坐标系和正确的时间轴上，
再用 IMU 做短时预测，
再用动捕位置校正漂移。
```

对你的实际系统，最重要的两行代码是：

```cpp
Eigen::Matrix3d R_WI = R_WR * R_RI;
Eigen::Vector3d a_W = R_WI * (acc_I - accel_bias_I) + gravity_W;
```

以及动捕观测模型：

```cpp
Eigen::Vector3d z_hat = p_WI - R_WR * r_RI_R;
Eigen::Vector3d residual = p_WR - z_hat;
```

这几行如果坐标系错了，后面所有卡尔曼参数调得再漂亮也没有意义。
