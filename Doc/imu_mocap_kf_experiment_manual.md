# IMU + 动捕卡尔曼融合实验操作文档

> 目标：把飞控 IMU 与动捕位姿融合，实时输出**机体坐标系下三轴速度**。  
> 你最终要得到的速度建议发布为：`/fusion/velocity_body`，其含义为：
>
> ```text
> vx_body：机体 x 轴速度，x_B 指向机头，正值表示向机头方向运动
> vy_body：机体 y 轴速度，y_B 指向机体右侧，正值表示向右运动
> vz_body：机体 z 轴速度，z_B 指向地面，正值表示向下运动
> ```

---

## 0. 先定实验路线：不要一开始就塞进 PX4

你现在最容易卡住的点不是 EKF 本身，而是：

```text
1. 坐标系到底对不对
2. IMU 和动捕时间戳到底有没有对齐
3. 动捕刚体原点和 IMU 原点不重合该怎么处理
4. 输出速度到底是世界系还是机体系
```

所以实验路线不要从 `/mavros/debug_value/send` 开始。

推荐路线是：

```text
阶段 A：ROS 端离线验证
    录 bag / csv
    离线回放 IMU + 动捕
    调通坐标系、时间同步、EKF、速度输出

阶段 B：ROS 端实时运行
    订阅动捕 PoseStamped
    订阅 MAVROS IMU
    输出机体系速度 /fusion/velocity_body

阶段 C：需要时再进 PX4
    若要 PX4 内部使用这个速度，再考虑 MAVLink ODOMETRY、自定义 MAVLink、或 debug 通道
```

如果你现在直接用 `/mavros/debug_value/send` 发送动捕数据进飞控，后面出现错误时很难判断是：

```text
坐标系错
时间戳错
MAVLink 通道丢包
PX4 端解析错
EKF 参数错
```

因此：**先在 ROS 端实现卡尔曼融合并输出速度，确认正确后，再考虑迁移到 PX4。**

---

## 1. 本实验需要的数据

### 1.1 动捕数据

你的动捕消息目前类似：

```yaml
header:
  stamp:
    sec: 27834
    nanosec: 133333000
  frame_id: world
pose:
  position:
    x: -0.7663
    y:  0.0515
    z:  1.6839
  orientation:
    x: -0.0223
    y: -0.8192
    z: -0.0354
    w: -0.5720
```

这类消息通常是：

```text
geometry_msgs/msg/PoseStamped
```

我们记为：

```text
p_WR：动捕刚体原点 R 在动捕世界系 W 下的位置
q_WR：动捕刚体坐标系 R 到动捕世界系 W 的姿态四元数
```

含义是：

\[
 v_W = R_{WR} v_R
\]

也就是说，`q_WR` 是把刚体系向量转到世界系。

---

### 1.2 IMU 数据

从飞控 / MAVROS 获取 IMU 数据，一般至少需要：

```text
acc_I  ：IMU 加速度计读数，表达在 IMU 坐标系 I 下，单位 m/s²
gyro_I ：IMU 陀螺仪角速度，表达在 IMU 坐标系 I 下，单位 rad/s
t_imu  ：IMU 时间戳，单位 s
```

ROS2 常见话题可能是：

```bash
/mavros/imu/data
/mavros/imu/data_raw
```

你需要自己确认实际话题名：

```bash
ros2 topic list | grep imu
ros2 topic echo /mavros/imu/data --once
ros2 topic echo /mavros/imu/data_raw --once
```

优先使用带原始线加速度和角速度的 IMU 数据。注意：有些 `sensor_msgs/Imu` 里的 `linear_acceleration` 是否已经去重力，取决于驱动和中间层。后面会用静止重力检查判断。

---

## 2. 四个坐标系的定义

你现在实际有四个坐标系：

```text
W：动捕世界坐标系，实验室固定
R：动捕刚体坐标系，固连在机器人上
I：IMU 坐标系，固连在飞控/机器人上
B：机体坐标系，固连在机器人上
```

机体坐标系按你的描述定义为：

```text
x_B：指向机头
y_B：指向机体右侧
z_B：指向地面
```

这是典型 FRD 坐标系：

```text
F：Forward，前
R：Right，右
D：Down，下
```

注意：如果你把 `x_B` 画向机头、`z_B` 画向地面，那么为了保持右手系，`y_B` 必须指向机体右侧。否则你会得到左手系，旋转矩阵行列式会变成 `-1`，后面所有四元数计算都会出问题。

---

## 3. 全文统一的旋转约定

后面所有旋转矩阵都采用：

\[
 v_A = R_{AB} v_B
\]

意思是：

```text
R_AB：把 B 坐标系下的向量转换到 A 坐标系下
```

例子：

\[
 v_W = R_{WI} v_I
\]

表示把 IMU 坐标系下的向量转到动捕世界系。

四元数也用相同含义：

```cpp
v_W = q_WI * v_I;
```

变量名必须带坐标系，不要写模糊变量名。

建议你在代码里只使用下面这种命名：

```cpp
p_WR    // R 原点在 W 系下的位置
q_WR    // R -> W 的四元数
R_WR    // R -> W 的旋转矩阵
R_RI    // I -> R 的固定旋转外参
r_RI_R  // 从 R 原点指向 I 原点的杆臂，表达在 R 系下
acc_I   // IMU 加速度，I 系
gyro_I  // IMU 角速度，I 系
v_WI    // IMU 原点速度，W 系
v_BQ    // 目标点 Q 的速度，B 系
```

---

## 4. 本实验的 EKF 估计什么

滤波器内部建议估计：

\[
 x =
 \begin{bmatrix}
 p_I^W \\
 v_I^W \\
 b_a^I \\
 r_{RI}^R
 \end{bmatrix}
\]

各项含义：

```text
p_I^W   ：IMU 原点 I 在动捕世界系 W 下的位置
v_I^W   ：IMU 原点 I 在动捕世界系 W 下的速度
b_a^I   ：IMU 加速度计零偏，表达在 IMU 系 I 下
r_RI^R  ：从动捕刚体原点 R 指向 IMU 原点 I 的杆臂，表达在 R 系下
```

为什么内部用世界系？因为动捕位置天然是世界系位置，IMU 加速度也可以通过姿态变换到世界系，这样预测和校正统一。

你最终要的机体系速度，不在 EKF 内部直接估，而是在 EKF 输出后做一次坐标变换和杆臂修正。

---

## 5. 两条核心公式

### 5.1 IMU 加速度转到世界系

IMU 加速度计读数通常是 specific force。静止时，模长通常接近 `9.81 m/s²`。

预测时需要得到世界系线加速度：

\[
 a_I^W = R_{WI}(a_I-b_a)+g^W
\]

如果动捕世界系 `z_W` 向上，则：

\[
 g^W = [0,0,-9.80665]^T
\]

C++：

```cpp
Eigen::Vector3d gravity_W(0.0, 0.0, -9.80665);
Eigen::Vector3d a_W = R_WI * (acc_I - accel_bias_I) + gravity_W;
```

静止时检查：

```cpp
Eigen::Vector3d a_W_static = R_WI * acc_I + gravity_W;
```

机器人静止时，`a_W_static` 应接近 `[0,0,0]`。

---

### 5.2 动捕刚体原点和 IMU 原点的关系

动捕给的是刚体原点：

\[
 p_R^W
\]

滤波器状态里保存的是 IMU 原点：

\[
 p_I^W
\]

如果：

\[
 r_{RI}^R
\]

表示从 `R` 原点指向 `I` 原点的向量，表达在 `R` 系下，那么：

\[
 p_I^W = p_R^W + R_{WR} r_{RI}^R
\]

也可以写成观测模型：

\[
 p_R^W = p_I^W - R_{WR}r_{RI}^R
\]

C++：

```cpp
Eigen::Vector3d p_WI = p_WR + R_WR * r_RI_R;
```

---

## 6. 最终如何输出机体系三轴速度

EKF 输出：

\[
 v_I^W
\]

也就是：

```text
IMU 原点速度，表达在动捕世界系 W 下
```

但你需要机体系速度。

先明确你要哪个点的速度。

### 6.1 如果你要 IMU 原点的机体系速度

\[
 v_I^B = R_{WB}^T v_I^W
\]

C++：

```cpp
Eigen::Vector3d v_WI = ekf.velocity_WI();
Eigen::Matrix3d R_WB = q_WB.normalized().toRotationMatrix();
Eigen::Vector3d v_BI = R_WB.transpose() * v_WI;
```

其中：

```text
q_WB：机体坐标系 B 到动捕世界系 W 的姿态
```

如果动捕刚体系 R 就等于机体系 B，则：

```cpp
q_WB = q_WR;
```

如果不等于，则需要固定外参：

\[
R_{WB} = R_{WR}R_{RB}
\]

其中 `R_RB` 表示 `B -> R`。

---

### 6.2 如果你要机体中心/质心 Q 的机体系速度

刚体上不同点速度不同。

公式：

\[
 v_Q^B = R_{WB}^T v_I^W + \omega_B \times r_{IQ}^B
\]

其中：

```text
Q       ：你关心的点，比如机体坐标系原点、质心、控制点
r_IQ_B  ：从 IMU 原点 I 指向目标点 Q 的向量，表达在 B 系下
ω_B     ：机体系角速度
```

C++：

```cpp
Eigen::Vector3d v_BQ = R_WB.transpose() * v_WI + omega_B.cross(r_IQ_B);
```

第一版实验可以先让：

```cpp
r_IQ_B = Eigen::Vector3d::Zero();
```

也就是先输出 IMU 原点速度。等方向、时间同步、EKF 都对了，再加目标点杆臂修正。

---

## 7. 实验总流程

严格按下面顺序推进。

```text
阶段 1：确认话题和数据单位
阶段 2：录制原始数据 bag
阶段 3：确认坐标系
阶段 4：估计时间偏移 tau
阶段 5：离线跑 EKF
阶段 6：实时跑 ROS 端 EKF
阶段 7：检验机体系三轴速度
阶段 8：需要时再接 PX4 或 debug 通道
```

每个阶段都有“通过标准”。只要某阶段没通过，不要进入下一阶段。

---

# 阶段 1：确认话题和数据单位

## 1.1 确认动捕话题

运行：

```bash
ros2 topic list | grep -E "mocap|pose|vrpn|rigid|tracker"
```

找到动捕 PoseStamped 话题，例如：

```bash
/mocap/rigid_body/pose
```

查看一帧：

```bash
ros2 topic echo /mocap/rigid_body/pose --once
```

你要确认：

```text
header.stamp.sec
header.stamp.nanosec
pose.position.x/y/z
pose.orientation.x/y/z/w
```

时间戳转秒：

```cpp
double t = static_cast<double>(sec) + static_cast<double>(nanosec) * 1e-9;
```

注意：`sec` 和 `nanosec` 不能二选一，必须合成完整时间戳。

---

## 1.2 确认 IMU 话题

运行：

```bash
ros2 topic list | grep imu
```

查看：

```bash
ros2 topic echo /mavros/imu/data --once
ros2 topic echo /mavros/imu/data_raw --once
```

你要确认：

```text
header.stamp
linear_acceleration.x/y/z
angular_velocity.x/y/z
```

单位要求：

```text
linear_acceleration：m/s²
angular_velocity：rad/s
```

如果角速度是 deg/s，要乘：

\[
\pi/180
\]

如果加速度单位是 g，要乘：

\[
9.80665
\]

---

## 1.3 确认频率

```bash
ros2 topic hz /mocap/rigid_body/pose
ros2 topic hz /mavros/imu/data_raw
```

建议：

```text
动捕：30 Hz 以上，最好 50~100 Hz
IMU ：50 Hz 以上，最好 100~500 Hz
```

如果动捕只有 10 Hz 以下，实时速度会比较差。

---

## 阶段 1 通过标准

```text
[ ] 能 echo 到动捕 PoseStamped
[ ] 能 echo 到 IMU 数据
[ ] 动捕位置单位确认是 m
[ ] IMU 加速度单位确认是 m/s²
[ ] IMU 角速度单位确认是 rad/s
[ ] 两个话题都有 header.stamp
```

---

# 阶段 2：录制原始数据

不要一开始就实时调。先录 bag。

```bash
mkdir -p ~/mocap_imu_fusion_bags
cd ~/mocap_imu_fusion_bags

ros2 bag record \
  /mocap/rigid_body/pose \
  /mavros/imu/data_raw \
  /mavros/imu/data
```

如果你只有一个 IMU 话题，就只录那个。

建议录三段数据：

```text
bag_01_static：静止 20 秒
bag_02_translation：尽量不转动，沿 W 系 x/y/z 方向移动
bag_03_excitation：快速前后、左右、上下晃动，并带一些转动，用于时间同步
```

动作要求：

```text
不要只静止
不要只匀速运动
要有明显加减速
要有非周期性动作
```

---

## 阶段 2 通过标准

```text
[ ] 静止 bag 至少 20 秒
[ ] 平移 bag 至少 20 秒
[ ] 时间同步激励 bag 至少 20 秒
[ ] bag 回放时两个话题都正常
```

检查 bag：

```bash
ros2 bag info <bag_folder>
ros2 bag play <bag_folder>
```

---

# 阶段 3：确认坐标系

这个阶段不要运行 EKF，只做坐标系检查。

## 3.1 确定 R_RI

`R_RI` 的含义：

```text
v_R = R_RI * v_I
```

如果你确认 IMU 坐标系 I 和动捕刚体系 R 完全同向，只有平移没有旋转，则：

```cpp
Eigen::Matrix3d R_RI = Eigen::Matrix3d::Identity();
```

如果不是完全同向，就按轴构造矩阵。

构造规则：

```cpp
R_RI.col(0) = x_I_axis_expressed_in_R;
R_RI.col(1) = y_I_axis_expressed_in_R;
R_RI.col(2) = z_I_axis_expressed_in_R;
```

写完后检查：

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

如果 `det = -1`，说明你写成了左手系。

---

## 3.2 静止重力检查

从静止 bag 里取数据，计算：

```cpp
Eigen::Matrix3d R_WR = q_WR.normalized().toRotationMatrix();
Eigen::Matrix3d R_WI = R_WR * R_RI;
Eigen::Vector3d gravity_W(0.0, 0.0, -9.80665);

Eigen::Vector3d a_W_static = R_WI * acc_I + gravity_W;
```

静止时应该：

```text
|a_W_static| < 0.3 ~ 0.5 m/s²
```

如果结果接近 `19.6`，通常是：

```text
重力符号错
IMU 加速度已经去重力
q_WR 方向反了
R_RI 错了
```

这个检查不过，不要运行 EKF。

---

## 3.3 单轴平移检查

让机器人尽量不转动，沿动捕世界系方向移动。

如果沿 `+x_W` 移动，则动捕位置应该：

```text
p_WR.x 增大
p_WR.y 变化小
p_WR.z 变化小
```

如果沿 `+y_W` 移动，则：

```text
p_WR.y 增大
```

如果竖直向上移动，并且 W 系 z 向上，则：

```text
p_WR.z 增大
```

这个阶段是检查动捕世界系方向，不涉及 IMU。

---

## 3.4 单轴转动检查

原地绕竖直方向转动，计算：

```cpp
Eigen::Vector3d omega_R = R_RI * gyro_I;
Eigen::Vector3d omega_W = R_WR * omega_R;
```

如果你绕 `+z_W` 方向转，`omega_W.z()` 应该为正。符号反了就先修坐标系。

---

## 阶段 3 通过标准

```text
[ ] R_RI 行列式为 +1
[ ] 静止重力补偿后接近 0
[ ] 沿 W 系单轴移动时，动捕位置方向正确
[ ] 单轴转动时，gyro 转到 W 系后符号正确
```

---

# 阶段 4：估计 IMU 与动捕时间偏移

## 4.1 时间偏移定义

统一定义：

\[
 t_{imu} = t_{mocap} + \tau
\]

代码里：

```cpp
double t_mocap_aligned = t_mocap + tau_mocap_to_imu;
```

如果估计出：

```text
tau_mocap_to_imu = 0.018
```

则动捕进入 EKF 前要：

```cpp
t_mocap_aligned = t_mocap + 0.018;
```

---

## 4.2 用两个标量信号互相关

构造：

```text
IMU 信号：
    s_imu(t) = ||acc_I(t)||

动捕信号：
    s_mocap(t) = ||a_mocap_W(t) - g_W||
```

其中 `a_mocap_W` 由动捕位置二阶差分得到。

对每个候选 `tau`，计算：

```text
corr(tau) = correlation( s_mocap(t), s_imu(t + tau) )
```

相关性最大的 `tau` 就是时间偏移。

---

## 4.3 Python 离线脚本

建议先用 Python 处理 bag 导出的 csv。最少需要四列：

```text
imu.csv:
    t, ax, ay, az

mocap.csv:
    t, x, y, z
```

保存为 `estimate_time_offset.py`：

```python
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from scipy.interpolate import interp1d

G = np.array([0.0, 0.0, -9.80665])


def moving_average(y, half_window=3):
    out = np.zeros_like(y)
    n = len(y)
    for i in range(n):
        i0 = max(0, i - half_window)
        i1 = min(n - 1, i + half_window)
        out[i] = np.mean(y[i0:i1 + 1])
    return out


def mocap_acc_signal(t, p):
    ts = []
    sig = []
    for k in range(1, len(t) - 1):
        dt1 = t[k] - t[k - 1]
        dt2 = t[k + 1] - t[k]
        if dt1 <= 1e-6 or dt2 <= 1e-6:
            continue
        v_prev = (p[k] - p[k - 1]) / dt1
        v_next = (p[k + 1] - p[k]) / dt2
        a = 2.0 * (v_next - v_prev) / (dt1 + dt2)
        ts.append(t[k])
        sig.append(np.linalg.norm(a - G))
    return np.array(ts), np.array(sig)


def normalized_corr_for_tau(t_mocap, y_mocap, t_imu, y_imu, tau):
    f_imu = interp1d(t_imu, y_imu, bounds_error=False, fill_value=np.nan)
    y_imu_shifted = f_imu(t_mocap + tau)

    valid = np.isfinite(y_mocap) & np.isfinite(y_imu_shifted)
    x = y_mocap[valid]
    y = y_imu_shifted[valid]

    if len(x) < 20:
        return -np.inf

    x = x - np.mean(x)
    y = y - np.mean(y)
    denom = np.sqrt(np.sum(x * x) * np.sum(y * y))
    if denom < 1e-12:
        return -np.inf
    return np.sum(x * y) / denom


def estimate_tau(t_mocap, y_mocap, t_imu, y_imu,
                 tau_min=-0.1, tau_max=0.1, tau_step=0.001):
    taus = np.arange(tau_min, tau_max + 0.5 * tau_step, tau_step)
    corrs = np.array([
        normalized_corr_for_tau(t_mocap, y_mocap, t_imu, y_imu, tau)
        for tau in taus
    ])
    idx = np.nanargmax(corrs)
    return taus[idx], corrs[idx], taus, corrs


imu = pd.read_csv("imu.csv")
mocap = pd.read_csv("mocap.csv")

t_imu = imu["t"].to_numpy()
acc = imu[["ax", "ay", "az"]].to_numpy()
s_imu = np.linalg.norm(acc, axis=1)

t_mocap_raw = mocap["t"].to_numpy()
p = mocap[["x", "y", "z"]].to_numpy()
t_mocap, s_mocap = mocap_acc_signal(t_mocap_raw, p)

s_imu = moving_average(s_imu, 3)
s_mocap = moving_average(s_mocap, 3)

tau, corr, taus, corrs = estimate_tau(
    t_mocap, s_mocap, t_imu, s_imu,
    tau_min=-0.100,
    tau_max=0.100,
    tau_step=0.001
)

print("tau_mocap_to_imu =", tau, "s")
print("max_corr =", corr)

plt.figure()
plt.plot(taus, corrs)
plt.xlabel("tau_mocap_to_imu [s]")
plt.ylabel("normalized correlation")
plt.grid(True)
plt.show()

f_imu = interp1d(t_imu, s_imu, bounds_error=False, fill_value=np.nan)
s_imu_aligned = f_imu(t_mocap + tau)

plt.figure()
plt.plot(t_mocap, s_mocap - np.mean(s_mocap), label="mocap")
plt.plot(t_mocap, s_imu_aligned - np.nanmean(s_imu_aligned), label="imu aligned")
plt.legend()
plt.grid(True)
plt.show()
```

---

## 阶段 4 通过标准

```text
[ ] tau-corr 曲线有明显峰值
[ ] max_corr 最好 > 0.6，至少应 > 0.3
[ ] 对齐后两个信号的波峰基本重合
[ ] 得到 tau_mocap_to_imu
```

如果相关性很差，重新录同步 bag，动作要更明显，尤其要有上下晃动和快速加减速。

---

# 阶段 5：实现 EKF

## 5.1 新建 ROS2 包

```bash
cd ~/ros2_ws/src
ros2 pkg create imu_mocap_fusion --build-type ament_cmake --dependencies \
  rclcpp geometry_msgs sensor_msgs std_msgs Eigen3
```

如果你的系统里 `Eigen3` 依赖不能这样加，后面手动改 `CMakeLists.txt`。

目录建议：

```text
imu_mocap_fusion/
  include/imu_mocap_fusion/ImuMocapLeverArmEkf.hpp
  src/imu_mocap_fusion_node.cpp
  CMakeLists.txt
  package.xml
```

---

## 5.2 EKF 头文件

保存为：

```text
include/imu_mocap_fusion/ImuMocapLeverArmEkf.hpp
```

```cpp
#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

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

    Vec3 gravity_W = Vec3(0.0, 0.0, -9.80665);

    double sigma_acc = 1.5;
    double sigma_acc_bias_rw = 0.02;
    double sigma_lever_rw = 0.0;
    double sigma_mocap_pos = 0.005;

    double init_pos_std   = 0.02;
    double init_vel_std   = 0.8;
    double init_bias_std  = 0.5;
    double init_lever_std = 0.05;

    double max_predict_dt = 0.01;

    bool use_mocap_gate = true;
    double mocap_gate_chi2 = 16.27;

    double out_of_sequence_tolerance = 1e-4;
  };

  explicit ImuMocapLeverArmEkf(const Options& opt = Options())
      : opt_(opt) {
    resetInternal();
  }

  bool setRotation_RI(const Mat3& R_RI) {
    if (!isValidRotation(R_RI)) {
      return false;
    }
    R_RI_ = R_RI;
    return true;
  }

  bool initialized() const { return initialized_; }

  double time() const { return t_; }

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
    x_.segment<3>(0) = p_WR + R_WR * r_RI_R0;
    x_.segment<3>(3) = v_WI0;
    x_.segment<3>(6) = accel_bias0;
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

  bool predictImu(
      double t,
      const Vec3& acc_I,
      const Eigen::Quaterniond& q_WR_raw) {
    if (!initialized_) {
      return false;
    }
    if (!std::isfinite(t) || !acc_I.allFinite() || !q_WR_raw.coeffs().allFinite()) {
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

  bool updateMocapPose(
      double t_mocap,
      const Vec3& p_WR,
      const Eigen::Quaterniond& q_WR_raw) {
    if (!std::isfinite(t_mocap) || !p_WR.allFinite() || !q_WR_raw.coeffs().allFinite()) {
      return false;
    }

    Eigen::Quaterniond q_WR = q_WR_raw.normalized();

    if (!initialized_) {
      resetFromMocap(t_mocap, p_WR, q_WR, Vec3::Zero());
      return true;
    }

    if (t_mocap > t_) {
      if (have_last_imu_) {
        predictImu(t_mocap, last_acc_I_, q_WR);
      } else {
        t_ = t_mocap;
      }
    }

    if (t_mocap < t_ - opt_.out_of_sequence_tolerance) {
      return false;
    }

    return correctMocap(p_WR, q_WR);
  }

  Vec3 position_WI() const { return x_.segment<3>(0); }
  Vec3 velocity_WI() const { return x_.segment<3>(3); }
  Vec3 accelBias_I() const { return x_.segment<3>(6); }
  Vec3 leverArm_RI_R() const { return x_.segment<3>(9); }
  Vec3 lastMocapResidual() const { return last_mocap_residual_; }
  double lastMocapChi2() const { return last_mocap_chi2_; }

private:
  static double sqr(double x) { return x * x; }

  static bool isValidRotation(const Mat3& R) {
    const double det = R.determinant();
    const double err = (R.transpose() * R - Mat3::Identity()).norm();
    return std::isfinite(det) && std::abs(det - 1.0) < 1e-6 && err < 1e-6;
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

  void predictStep(double dt, const Vec3& acc_I, const Eigen::Quaterniond& q_WR) {
    Mat3 R_WR = q_WR.normalized().toRotationMatrix();
    Mat3 R_WI = R_WR * R_RI_;

    Vec3 b_a = x_.segment<3>(6);
    Vec3 a_W = R_WI * (acc_I - b_a) + opt_.gravity_W;

    x_.segment<3>(0) += x_.segment<3>(3) * dt + 0.5 * a_W * dt * dt;
    x_.segment<3>(3) += a_W * dt;

    Mat12 F = Mat12::Identity();
    F.block<3, 3>(0, 3) = dt * Mat3::Identity();
    F.block<3, 3>(0, 6) = -0.5 * dt * dt * R_WI;
    F.block<3, 3>(3, 6) = -dt * R_WI;

    Mat12 Q = Mat12::Zero();

    Mat123 G_acc;
    G_acc.setZero();
    G_acc.block<3, 3>(0, 0) = 0.5 * dt * dt * R_WI;
    G_acc.block<3, 3>(3, 0) = dt * R_WI;

    Q += sqr(opt_.sigma_acc) * G_acc * G_acc.transpose();
    Q.block<3, 3>(6, 6) += sqr(opt_.sigma_acc_bias_rw) * dt * Mat3::Identity();
    Q.block<3, 3>(9, 9) += sqr(opt_.sigma_lever_rw) * dt * Mat3::Identity();

    P_ = F * P_ * F.transpose() + Q;
    symmetrize(P_);
  }

  bool correctMocap(const Vec3& p_WR, const Eigen::Quaterniond& q_WR) {
    Mat3 R_WR = q_WR.normalized().toRotationMatrix();

    Vec3 p_WI = x_.segment<3>(0);
    Vec3 r_RI_R = x_.segment<3>(9);

    Vec3 z_hat = p_WI - R_WR * r_RI_R;
    Vec3 y = p_WR - z_hat;

    Mat312 H;
    H.setZero();
    H.block<3, 3>(0, 0) = Mat3::Identity();
    H.block<3, 3>(0, 9) = -R_WR;

    Mat3 R_meas = sqr(opt_.sigma_mocap_pos) * Mat3::Identity();
    Mat3 S = H * P_ * H.transpose() + R_meas;

    Eigen::LDLT<Mat3> ldlt(S);
    if (ldlt.info() != Eigen::Success) {
      return false;
    }

    Vec3 Sinv_y = ldlt.solve(y);
    double chi2 = y.dot(Sinv_y);

    last_mocap_residual_ = y;
    last_mocap_chi2_ = chi2;

    if (opt_.use_mocap_gate && chi2 > opt_.mocap_gate_chi2) {
      return false;
    }

    Mat123 K = P_ * H.transpose() * ldlt.solve(Mat3::Identity());
    x_ += K * y;

    Mat12 I = Mat12::Identity();
    Mat12 I_KH = I - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R_meas * K.transpose();
    symmetrize(P_);

    return true;
  }

  static void symmetrize(Mat12& M) {
    M = 0.5 * (M + M.transpose());
  }

private:
  Options opt_;
  Vec12 x_;
  Mat12 P_;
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

## 5.3 ROS2 节点代码

保存为：

```text
src/imu_mocap_fusion_node.cpp
```

第一版节点功能：

```text
订阅动捕 PoseStamped
订阅 IMU sensor_msgs/Imu
EKF 输出：
    /fusion/velocity_world_imu
    /fusion/velocity_body
```

代码：

```cpp
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <mutex>

#include "imu_mocap_fusion/ImuMocapLeverArmEkf.hpp"

class ImuMocapFusionNode : public rclcpp::Node {
public:
  ImuMocapFusionNode()
      : Node("imu_mocap_fusion_node") {
    declareParameters();
    loadParameters();

    ImuMocapLeverArmEkf::Options opt;
    opt.gravity_W = gravity_W_;
    opt.sigma_acc = sigma_acc_;
    opt.sigma_acc_bias_rw = sigma_acc_bias_rw_;
    opt.sigma_mocap_pos = sigma_mocap_pos_;
    opt.init_lever_std = init_lever_std_;

    ekf_ = std::make_unique<ImuMocapLeverArmEkf>(opt);

    if (!ekf_->setRotation_RI(R_RI_)) {
      throw std::runtime_error("Invalid R_RI. det must be +1 and R^T R must be I.");
    }

    mocap_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        mocap_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&ImuMocapFusionNode::onMocap, this, std::placeholders::_1));

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_,
        rclcpp::SensorDataQoS(),
        std::bind(&ImuMocapFusionNode::onImu, this, std::placeholders::_1));

    vel_world_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        "/fusion/velocity_world_imu", 10);

    vel_body_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
        "/fusion/velocity_body", 10);

    RCLCPP_INFO(get_logger(), "IMU + mocap fusion node started.");
  }

private:
  static double stampToSec(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
  }

  static Eigen::Quaterniond quatFromMsg(const geometry_msgs::msg::Quaternion& q) {
    Eigen::Quaterniond out(q.w, q.x, q.y, q.z);
    out.normalize();
    return out;
  }

  void declareParameters() {
    declare_parameter<std::string>("mocap_topic", "/mocap/rigid_body/pose");
    declare_parameter<std::string>("imu_topic", "/mavros/imu/data_raw");

    declare_parameter<double>("tau_mocap_to_imu", 0.0);

    declare_parameter<double>("sigma_acc", 1.5);
    declare_parameter<double>("sigma_acc_bias_rw", 0.02);
    declare_parameter<double>("sigma_mocap_pos", 0.005);
    declare_parameter<double>("init_lever_std", 0.05);

    // gravity_W，默认 W 系 z 向上
    declare_parameter<double>("gravity_x", 0.0);
    declare_parameter<double>("gravity_y", 0.0);
    declare_parameter<double>("gravity_z", -9.80665);

    // r_RI_R：从动捕刚体原点 R 指向 IMU 原点 I，表达在 R 系下
    declare_parameter<double>("r_RI_R_x", 0.0);
    declare_parameter<double>("r_RI_R_y", 0.0);
    declare_parameter<double>("r_RI_R_z", 0.0);

    // r_IQ_B：从 IMU 原点 I 指向目标速度点 Q，表达在 B 系下
    // 第一版可以设为 0，表示输出 IMU 原点速度
    declare_parameter<double>("r_IQ_B_x", 0.0);
    declare_parameter<double>("r_IQ_B_y", 0.0);
    declare_parameter<double>("r_IQ_B_z", 0.0);
  }

  void loadParameters() {
    mocap_topic_ = get_parameter("mocap_topic").as_string();
    imu_topic_ = get_parameter("imu_topic").as_string();

    tau_mocap_to_imu_ = get_parameter("tau_mocap_to_imu").as_double();

    sigma_acc_ = get_parameter("sigma_acc").as_double();
    sigma_acc_bias_rw_ = get_parameter("sigma_acc_bias_rw").as_double();
    sigma_mocap_pos_ = get_parameter("sigma_mocap_pos").as_double();
    init_lever_std_ = get_parameter("init_lever_std").as_double();

    gravity_W_ = Eigen::Vector3d(
        get_parameter("gravity_x").as_double(),
        get_parameter("gravity_y").as_double(),
        get_parameter("gravity_z").as_double());

    r_RI_R0_ = Eigen::Vector3d(
        get_parameter("r_RI_R_x").as_double(),
        get_parameter("r_RI_R_y").as_double(),
        get_parameter("r_RI_R_z").as_double());

    r_IQ_B_ = Eigen::Vector3d(
        get_parameter("r_IQ_B_x").as_double(),
        get_parameter("r_IQ_B_y").as_double(),
        get_parameter("r_IQ_B_z").as_double());

    // 第一版：假设 I 与 R 坐标轴同向。如果不一致，你必须改这里。
    R_RI_ = Eigen::Matrix3d::Identity();

    // 第一版：假设 R 与 B 坐标轴同向。如果不一致，你必须改这里。
    R_RB_ = Eigen::Matrix3d::Identity();
  }

  void onMocap(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);

    Eigen::Vector3d p_WR(
        msg->pose.position.x,
        msg->pose.position.y,
        msg->pose.position.z);

    Eigen::Quaterniond q_WR = quatFromMsg(msg->pose.orientation);

    double t_mocap = stampToSec(msg->header.stamp);
    double t_aligned = t_mocap + tau_mocap_to_imu_;

    last_q_WR_ = q_WR;
    have_mocap_pose_ = true;

    if (!ekf_->initialized()) {
      ekf_->resetFromMocap(t_aligned, p_WR, q_WR, r_RI_R0_);
      return;
    }

    ekf_->updateMocapPose(t_aligned, p_WR, q_WR);

    publishVelocity(msg->header.stamp);
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!have_mocap_pose_) {
      return;
    }

    Eigen::Vector3d acc_I(
        msg->linear_acceleration.x,
        msg->linear_acceleration.y,
        msg->linear_acceleration.z);

    last_gyro_I_ = Eigen::Vector3d(
        msg->angular_velocity.x,
        msg->angular_velocity.y,
        msg->angular_velocity.z);

    double t_imu = stampToSec(msg->header.stamp);

    if (ekf_->initialized()) {
      ekf_->predictImu(t_imu, acc_I, last_q_WR_);
      publishVelocity(msg->header.stamp);
    }
  }

  void publishVelocity(const builtin_interfaces::msg::Time& stamp) {
    if (!ekf_->initialized()) {
      return;
    }

    Eigen::Vector3d v_WI = ekf_->velocity_WI();

    geometry_msgs::msg::Vector3Stamped msg_w;
    msg_w.header.stamp = stamp;
    msg_w.header.frame_id = "world";
    msg_w.vector.x = v_WI.x();
    msg_w.vector.y = v_WI.y();
    msg_w.vector.z = v_WI.z();
    vel_world_pub_->publish(msg_w);

    Eigen::Matrix3d R_WR = last_q_WR_.normalized().toRotationMatrix();
    Eigen::Matrix3d R_WB = R_WR * R_RB_;

    // gyro_I -> gyro_B
    // R_RI: I -> R, R_RB: B -> R，所以 R_BR = R_RB^T
    // omega_R = R_RI * omega_I
    // omega_B = R_BR * omega_R = R_RB^T * R_RI * omega_I
    Eigen::Vector3d omega_B = R_RB_.transpose() * R_RI_ * last_gyro_I_;

    // 目标点 Q 的机体系速度
    // 第一版 r_IQ_B = 0，即输出 IMU 原点速度
    Eigen::Vector3d v_BQ = R_WB.transpose() * v_WI + omega_B.cross(r_IQ_B_);

    geometry_msgs::msg::Vector3Stamped msg_b;
    msg_b.header.stamp = stamp;
    msg_b.header.frame_id = "body_frd";
    msg_b.vector.x = v_BQ.x();
    msg_b.vector.y = v_BQ.y();
    msg_b.vector.z = v_BQ.z();
    vel_body_pub_->publish(msg_b);
  }

private:
  std::string mocap_topic_;
  std::string imu_topic_;

  double tau_mocap_to_imu_ = 0.0;

  double sigma_acc_ = 1.5;
  double sigma_acc_bias_rw_ = 0.02;
  double sigma_mocap_pos_ = 0.005;
  double init_lever_std_ = 0.05;

  Eigen::Vector3d gravity_W_ = Eigen::Vector3d(0.0, 0.0, -9.80665);

  Eigen::Matrix3d R_RI_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d R_RB_ = Eigen::Matrix3d::Identity();

  Eigen::Vector3d r_RI_R0_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d r_IQ_B_ = Eigen::Vector3d::Zero();

  std::unique_ptr<ImuMocapLeverArmEkf> ekf_;

  std::mutex mutex_;
  bool have_mocap_pose_ = false;
  Eigen::Quaterniond last_q_WR_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d last_gyro_I_ = Eigen::Vector3d::Zero();

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr mocap_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr vel_world_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr vel_body_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuMocapFusionNode>());
  rclcpp::shutdown();
  return 0;
}
```

---

## 5.4 CMakeLists.txt

```cmake
cmake_minimum_required(VERSION 3.10)
project(imu_mocap_fusion)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include)

add_executable(imu_mocap_fusion_node src/imu_mocap_fusion_node.cpp)

target_link_libraries(imu_mocap_fusion_node Eigen3::Eigen)

ament_target_dependencies(imu_mocap_fusion_node
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
)

install(TARGETS imu_mocap_fusion_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
```

编译：

```bash
cd ~/ros2_ws
colcon build --packages-select imu_mocap_fusion
source install/setup.bash
```

---

## 5.5 运行

```bash
ros2 run imu_mocap_fusion imu_mocap_fusion_node \
  --ros-args \
  -p mocap_topic:=/mocap/rigid_body/pose \
  -p imu_topic:=/mavros/imu/data_raw \
  -p tau_mocap_to_imu:=0.000 \
  -p r_RI_R_x:=0.000 \
  -p r_RI_R_y:=0.000 \
  -p r_RI_R_z:=0.000
```

把 `tau_mocap_to_imu` 换成阶段 4 估出来的值。

查看输出：

```bash
ros2 topic echo /fusion/velocity_body
ros2 topic echo /fusion/velocity_world_imu
```

查看频率：

```bash
ros2 topic hz /fusion/velocity_body
```

---

# 阶段 6：离线回放验证 EKF

先不要让机器人实时跑，先回放 bag：

```bash
ros2 bag play <bag_folder>
```

另一个终端运行融合节点：

```bash
ros2 run imu_mocap_fusion imu_mocap_fusion_node --ros-args \
  -p mocap_topic:=/mocap/rigid_body/pose \
  -p imu_topic:=/mavros/imu/data_raw \
  -p tau_mocap_to_imu:=<你的tau>
```

用 PlotJuggler 看：

```text
/fusion/velocity_body/vector/x
/fusion/velocity_body/vector/y
/fusion/velocity_body/vector/z
/fusion/velocity_world_imu/vector/x
/fusion/velocity_world_imu/vector/y
/fusion/velocity_world_imu/vector/z
```

---

## 阶段 6 通过标准

### 静止 bag

机器人静止时：

```text
|vx_body| < 0.03 ~ 0.08 m/s
|vy_body| < 0.03 ~ 0.08 m/s
|vz_body| < 0.03 ~ 0.08 m/s
```

如果静止速度很大，优先检查：

```text
1. acc_I 是否已经去重力
2. R_RI 是否正确
3. q_WR 是否方向正确
4. tau 是否错误
5. 动捕更新是否真的进入 EKF
```

---

### 单轴平移 bag

机体系定义：

```text
x_B：机头方向
y_B：机体右侧
z_B：地面方向
```

所以：

```text
机器人向机头方向移动：vx_body > 0
机器人向机尾方向移动：vx_body < 0
机器人向右移动：vy_body > 0
机器人向左移动：vy_body < 0
机器人向下移动：vz_body > 0
机器人向上移动：vz_body < 0
```

只要方向不对，不要调 EKF 参数，先调坐标系。

---

### 动捕残差

代码里没有单独发布残差，你可以后面加一个 publisher，或者临时打印：

```cpp
ekf_->lastMocapResidual()
ekf_->lastMocapChi2()
```

正常情况：

```text
残差多数时间在毫米到厘米级
chi2 大部分时间小于 16.27
```

如果经常触发 gating：

```text
sigma_mocap_pos 设太小
时间戳不同步
杆臂 r_RI_R 错
坐标系错
动捕跳点
```

---

# 阶段 7：实时运行

离线验证通过后，再实时运行。

终端 1：启动动捕发布节点。

终端 2：启动 MAVROS。

终端 3：启动融合节点：

```bash
ros2 run imu_mocap_fusion imu_mocap_fusion_node --ros-args \
  -p mocap_topic:=/mocap/rigid_body/pose \
  -p imu_topic:=/mavros/imu/data_raw \
  -p tau_mocap_to_imu:=<你的tau> \
  -p r_RI_R_x:=<你的粗略杆臂x> \
  -p r_RI_R_y:=<你的粗略杆臂y> \
  -p r_RI_R_z:=<你的粗略杆臂z>
```

终端 4：检查输出：

```bash
ros2 topic echo /fusion/velocity_body
ros2 topic hz /fusion/velocity_body
```

---

# 阶段 8：如何处理杆臂 r_RI_R

你前面说：

```text
IMU 坐标系和动捕刚体坐标系之间主要是平移关系，但平移距离无法精确测量
```

实验第一版不要追求在线估准杆臂。建议：

```text
1. 用尺子粗略量 r_RI_R
2. 误差 1~3 cm 可以接受
3. 先固定它，验证速度方向和大小
4. 等 EKF 基本稳定后，再考虑在线估计杆臂
```

如果你设置：

```text
r_RI_R = 0
```

也能跑，但当机器人有明显转动时，会引入速度误差：

\[
\Delta v \approx \omega r
\]

例如：

```text
角速度 5 rad/s
杆臂 0.1 m
```

误差大约：

```text
0.5 m/s
```

所以如果机器人会快速转动，不能长期忽略杆臂。

---

# 阶段 9：是否要发给 /mavros/debug_value/send

第一版不建议把主数据链路放在 `/mavros/debug_value/send`。

原因：

```text
1. debug_value 不是标准传感器融合输入
2. 一帧动捕至少需要位置 + 姿态 + 时间戳
3. 单个 debug value 发送多个字段会导致同一帧被拆散
4. 丢包后 PX4 端很难恢复
```

如果你只是调试，可以发这些：

```text
[p_x, p_y, p_z, q_w, q_x, q_y, q_z, t_rel, valid, quality]
```

含义：

```text
p_x,p_y,p_z：p_WR，单位 m
q_w,q_x,q_y,q_z：q_WR，单位四元数
t_rel：相对第一帧的时间，单位 s
valid：1 表示有效，0 表示无效
quality：100 表示质量好，0 表示不可用
```

但真正用于融合，推荐三种方式之一：

```text
方案 1：ROS 端完成 EKF，直接用速度结果
方案 2：用标准 MAVLink ODOMETRY / VISION_POSITION_ESTIMATE
方案 3：自定义 MAVLink 消息，把完整动捕帧发给 PX4
```

不要把 debug 通道作为最终工程方案。

---

# 参数调试建议

第一版参数：

```text
sigma_acc = 1.5
sigma_acc_bias_rw = 0.02
sigma_mocap_pos = 0.005
init_vel_std = 0.8
init_bias_std = 0.5
init_lever_std = 0.05
```

调参规则：

```text
速度太抖：
    减小 sigma_acc
    或增大 sigma_mocap_pos

速度响应太慢：
    增大 sigma_acc

静止速度慢慢漂：
    检查重力补偿
    检查动捕更新是否进 EKF
    适当增大 sigma_acc_bias_rw

动捕更新经常被拒绝：
    增大 sigma_mocap_pos
    检查 tau
    检查杆臂
```

---

# 最终检验标准

## 1. 坐标系检验

```text
[ ] R_RI.det() ≈ +1
[ ] R_RB.det() ≈ +1
[ ] 静止时 R_WI * acc_I + g_W ≈ 0
[ ] 单轴平移方向正确
[ ] 单轴转动 gyro 符号正确
```

---

## 2. 时间同步检验

```text
[ ] tau-corr 曲线有明显峰值
[ ] max_corr > 0.3，最好 > 0.6
[ ] 对齐后 IMU 和动捕加速度信号波峰重合
```

---

## 3. EKF 静止检验

静止 20 秒：

```text
|vx_body| < 0.03 ~ 0.08 m/s
|vy_body| < 0.03 ~ 0.08 m/s
|vz_body| < 0.03 ~ 0.08 m/s
```

---

## 4. 机体系速度方向检验

```text
向机头移动：vx_body > 0
向机尾移动：vx_body < 0
向右移动：vy_body > 0
向左移动：vy_body < 0
向下移动：vz_body > 0
向上移动：vz_body < 0
```

这个检查必须通过。否则输出速度即使平滑，也没有物理意义。

---

## 5. 与动捕微分速度对比

离线对比：

```text
EKF 速度 v_WI
动捕位置平滑微分得到的速度 v_mocap
```

要求：

```text
趋势一致
峰值时间基本对齐
方向一致
EKF 比直接微分更平滑
```

动捕微分速度不是最终真值，但可以作为 sanity check。

---

# 常见问题定位表

| 现象 | 优先检查 |
|---|---|
| 静止时速度很大 | 重力补偿、IMU 加速度是否去重力、R_RI、q_WR |
| 沿 x 运动，y 速度变化 | 坐标轴映射错 |
| 速度方向完全反 | q_WR 方向反、R_RB/R_RI 写反 |
| vz 符号和预期相反 | 机体系 z 是 down，世界系 z 是 up，检查转换 |
| 速度峰值滞后 | 时间偏移 tau 错 |
| 动捕更新经常被拒绝 | sigma_mocap_pos 太小、tau 错、杆臂错 |
| 速度很抖 | sigma_acc 太大、动捕姿态抖、动捕差分噪声 |
| 速度响应慢 | sigma_acc 太小 |
| 杆臂估计乱飞 | 时间同步错、旋转激励不足、外参旋转错 |

---

# 每天实验前的 10 项检查清单

```text
[ ] 动捕刚体没有丢失 tracking
[ ] 动捕位置单位是 m
[ ] 动捕姿态四元数顺序是 x,y,z,w，代码中构造 Eigen 时用 w,x,y,z
[ ] IMU 加速度单位是 m/s²
[ ] IMU 角速度单位是 rad/s
[ ] header.stamp 使用 sec + nanosec，不用 node->now()
[ ] tau_mocap_to_imu 已设置
[ ] R_RI 已通过 det 和静止重力检查
[ ] r_RI_R 已设置粗略值
[ ] /fusion/velocity_body 的三个轴符号已用手动运动验证
```

---

# 最小成功标准

你第一次实验不需要追求厘米级速度精度。只要达到下面标准，就说明系统主链路通了：

```text
1. 静止时机体系速度接近 0
2. 向机头移动时 vx_body 为正
3. 向右移动时 vy_body 为正
4. 向上移动时 vz_body 为负
5. 速度曲线比动捕直接差分更平滑
6. 加减速峰值没有明显滞后
```

达到这个标准后，再做：

```text
1. 更精确时间同步
2. 更精确杆臂标定
3. 更完整的姿态插值
4. 状态缓存和延迟回放
5. 迁移到 PX4 或 MAVLink 标准输入
```

---

# 你现在应该从哪里开始

按顺序做下面 6 件事：

```text
1. 确认动捕 topic 名和 IMU topic 名
2. 录 3 个 bag：静止、单轴平移、激励动作
3. 做静止重力检查，先把 R_RI 验证掉
4. 用互相关估计 tau_mocap_to_imu
5. 编译并运行本文给出的 ROS2 EKF 节点
6. 检查 /fusion/velocity_body 的三轴符号
```

如果第 3 步重力检查不过，不要继续。  
如果第 6 步三轴符号不过，不要调参数，先修坐标系。

这套流程跑通后，你就已经实现了：

```text
飞控 IMU + 动捕位姿 -> 卡尔曼融合 -> 机体系三轴速度
```
