# HydroAllocator 代码对比文档

- 左侧：当前仓库代码（你的代码）
- 右侧：师兄代码（`/home/px4/.codex/attachments/c44f728f-76c9-4869-85c6-a96c77eef61e/pasted-text.txt`）

> 说明：<mark>高亮</mark>表示本行与另一侧存在明显差异；未标记为结构相同/可视为一致。

## 1) 求解器公式与优化器（`func` / `J_func` / `optim`）

<table>
<tr>
<td width="50%">

### 你的代码
```cpp
Vector2f HydroAllocator::func(Vector2f x, NfParams p)
{
    float gamma = x(0);
    float T = x(1);

    Vector2f f_out;

    // qbar = 0.5 * rho * V^2 在外部为 _nf_params.v2
    float qbar = 0.5f * _param_hy_alt_speed.get() * _param_hy_alt_speed.get();
    qbar = 0.5f * p.v2;

    // 升阻力计算（基于 matlab 模版）
    float f_Li = qbar * _param_hy_wing_kl.get() * _param_hy_wing_kl.get() * (p.alpha0 + gamma);
    float f_Di = qbar * _param_hy_rt_max_thrust.get() * (_param_hy_th_max_gain.get() + (p.alpha0 + gamma) * (p.alpha0 + gamma));

    <mark>f_out(0) = p.Fx - (T * cosf(gamma) + f_Li * sinf(p.alpha0) - f_Di * cosf(p.alpha0));</mark>
    <mark>f_out(1) = p.Fz - (-T * sinf(gamma) - f_Li * cosf(p.alpha0) - f_Di * sinf(p.alpha0));</mark>

    return f_out;
}
```

```cpp
void HydroAllocator::optim(float x_array[2], NfParams p)
{
    Vector2f x(x_array);

    <mark>float Wx = p.Wx;</mark>
    <mark>float Wz = p.Wz;</mark>
    <mark>float mu = 0.05f;</mark>
    <mark>for (int i = 0; i < 16; i++)</mark>
    {
        <mark>SquareMatrix<float, 2> J = J_func(x, p);</mark>
        <mark>Vector2f f_out = func(x, p);</mark>

        <mark>SquareMatrix<float, 2> H;</mark>
        <mark>H(0, 0) = ... + mu;</mark>
        <mark>H(0, 1) = ...;</mark>
        <mark>H(1, 0) = ...;</mark>
        <mark>H(1, 1) = ... + mu;</mark>

        <mark>Vector2f g;</mark>
        <mark>g(0) = ...;</mark>
        <mark>g(1) = ...;</mark>

        <mark>SquareMatrix<float, 2> H_inv;
        inv(H, H_inv);
        Vector2f delta_x = - H_inv * g;</mark>

        <mark>if (delta_x.norm_squared() < 1e-12f) break;</mark>

        Vector2f x_new = x + delta_x;
        <mark>x_new(0) = constrain(x_new(0), -_param_hy_wing_max_a * DEG2RAD, ...);</mark>
        <mark>x_new(1) = constrain(x_new(1), 0.f, x1_max);</mark>

        x = x_new;
    }

    x.copyTo(x_array);
}
```

</td>
<td width="50%">

### 师兄代码
```cpp
Vector2f HydroAllocator::func(Vector2f x, NfParams p)
{
    float alpha = x(0);
    float T = x(1);

    Vector2f out;

    <mark>out(0) = p.Fx - p.KL*p.v2*(alpha+p.alpha0)*std::sin(p.alpha0) - T*std::cos(alpha);</mark>
    <mark>out(1) = p.Fz + p.KL*p.v2*(alpha+p.alpha0)*std::cos(p.alpha0) + T*std::sin(alpha);</mark>

    return out;
}
```

```cpp
void HydroAllocator::optim(float x_array[2], NfParams p)
{
    Vector2f x(x_array);
    SquareMatrix<float, 2> J;
    Vector2f func_out;
    SquareMatrix<float, 2> J_inv;
    Vector2f delta_x;
    Vector2f x_new;

    <mark>for(int i=0; i<10; i++)</mark>
    {
        J = J_func(x, p);
        func_out = func(x, p);

        <mark>inv(J, J_inv);
        delta_x = - J_inv * func_out;</mark>

        <mark>if(delta_x.norm_squared() < (float)1e-6) break;</mark>

        x_new = x + delta_x;

        <mark>x_new(0) = math::constrain(x_new(0), - _param_hy_wing_max_a.get(), _param_hy_wing_max_a.get());</mark>
        <mark>x_new(1) = math::constrain(x_new(1), 0.f, x1_max);</mark>

        x = x_new;
    }

    x.copyTo(x_array);
}
```

</td>
</tr>
</table>

---

## 2) 任务主流程：分配矩阵与分配输入

<table>
<tr>
<td width="50%">

### 你的代码（MATLAB版端口）
```cpp
// 以body推力/力矩直接构造目标并旋转
const float Fx_cmd = _hydro_thrust_setpoint_msg.xyz[0];
const float Fz_cmd = _hydro_thrust_setpoint_msg.xyz[2];
const float L_cmd = _hydro_torque_setpoint_msg.xyz[0];
const float N_cmd = _hydro_torque_setpoint_msg.xyz[2];

float v2 = _param_hy_alt_speed.get() * _param_hy_alt_speed.get();
// real speed via debug_vect optional

const float y1 =  _params.hy_vxrt_yaw_r[0];
const float y2 =  _params.hy_vxrt_yaw_r[1];

SquareMatrix<float, 4> B;
B(0, 0) = 1.f; B(0, 1) = 1.f;
B(1, 2) = 1.f; B(1, 3) = 1.f;
B(2, 2) = y1;  B(2, 3) = y2;
B(3, 0) = -y1; B(3, 1) = -y2;

Vector<float, 4> tau_cmd;
<mark>tau_cmd(0) = Fx_cmd * cosf(theta) - Fz_cmd * sinf(theta);</mark>
<mark>tau_cmd(1) = Fx_cmd * sinf(theta) + Fz_cmd * cosf(theta);</mark>
tau_cmd(2) = L_cmd;
tau_cmd(3) = N_cmd;

SquareMatrix<float, 4> B_inv;
inv(B, B_inv);
Vector<float, 4> u_m = B_inv * tau_cmd;

const float Fxb1 = u_m(0);
const float Fxb2 = u_m(1);
const float Fzb1 = u_m(2);
const float Fzb2 = u_m(3);
```

</td>
<td width="50%">

### 师兄代码（全量耦合分配）
```cpp
// 先把总期望推力平分到两翼，再叠加扭矩分配
float thrust_x[2];
thrust_x[0] = _hydro_thrust_setpoint_msg.xyz[0] / 2;
thrust_x[1] = thrust_x[0];
float thrust_z[2];
thrust_z[0] = _hydro_thrust_setpoint_msg.xyz[2] / 2;
thrust_z[1] = thrust_z[0];

float allocate_matrix_array[4][3] = {
    { _params.hy_vxrt_rol_r[0], _params.hy_vxrt_pit_r[0], _params.hy_vxrt_yaw_r[0] },
    { _params.hy_vzrt_rol_r[0], _params.hy_vzrt_pit_r[0], _params.hy_vzrt_yaw_r[0] },
    { _params.hy_vxrt_rol_r[1], _params.hy_vxrt_pit_r[1], _params.hy_vxrt_yaw_r[1] },
    { _params.hy_vzrt_rol_r[1], _params.hy_vzrt_pit_r[1], _params.hy_vzrt_yaw_r[1] }
};
Matrix<float, 4, 3> allocate_matrix(allocate_matrix_array);
Vector3f torque_vector(_hydro_torque_setpoint_msg.xyz);
Vector4f delta_force_vector;

delta_force_vector = allocate_matrix * torque_vector;
thrust_x[0] += delta_force_vector(0);
thrust_z[0] += delta_force_vector(1);
thrust_x[1] += delta_force_vector(2);
thrust_z[1] += delta_force_vector(3);
```

</td>
</tr>
</table>

---

## 3) 前置修正与初始化策略

<table>
<tr>
<td width="50%">

### 你的代码（新增/变化）
```cpp
// thrust_x 初值
float x[2][2] = { {0.f, 0.f}, {0.f, 0.f} };

// 设置权重
if (Fx_cmd < 0.f) {
    _nf_params.Wx = 0.1f;
    _nf_params.Wz = 1000.0f;
} else {
    _nf_params.Wx = 1.0f;
    _nf_params.Wz = 1.0f;
}

_nf_params.Fx = Fxb1;
_nf_params.Fz = Fzb1;
optim(x[0], _nf_params);
_nf_params.Fx = Fxb2;
_nf_params.Fz = Fzb2;
optim(x[1], _nf_params);
```

```cpp
// 分配模式仅保留模式0
if (allocate_mode == 0) {
    hydro_motors_msg.control[_params.hy_rt_idx[0] - 1] = x[0][1];
    hydro_motors_msg.control[_params.hy_rt_idx[1] - 1] = x[1][1];

    hydro_servos_msg.control[_params.hy_sv_idx[0] - 1] = x[0][0];
    hydro_servos_msg.control[_params.hy_sv_idx[1] - 1] = x[1][0];
}
```

</td>
<td width="50%">

### 师兄代码（原始）
```cpp
// 保留总推力分配后的初值（每翼x方向一半）
float x[2][2] = {
    {0, _hydro_thrust_setpoint_msg.xyz[0] / 2},
    {0, _hydro_thrust_setpoint_msg.xyz[0] / 2}
};

_nf_params.Fx = thrust_x[0];
_nf_params.Fz = thrust_z[0];
optim(x[0], _nf_params);
_nf_params.Fx = thrust_x[1];
_nf_params.Fz = thrust_z[1];
optim(x[1], _nf_params);
```

```cpp
if(allocate_mode == 0){
    // 优化解 + 飞机推力/舵面
}else if(allocate_mode == 1){
    // 固定舵面角 + 功率按推力分配
}else{
    // 手动增量混控（man_*）
}
```

</td>
</tr>
</table>

---

## 4) tilt 与消息发布差异（实物功能影响最大）

<table>
<tr>
<td width="50%">

### 你的代码
```cpp
// 当前版本：未包含 tilt 角度计算与 hydro_tilt_message 发布
// 仍保留 foldwing 赋值和输出
if (fdw_idx >= 1 && fdw_idx <= 8) {
    hydro_servos_msg.control[fdw_idx - 1] = _foldwing_sp;
}

_hydro_motors_pub.publish(hydro_motors_msg);
_hydro_servos_pub.publish(hydro_servos_msg);
hydro_allocate_message_msg.timestamp = hrt_absolute_time();
_hydro_allocate_message_pub.publish(hydro_allocate_message_msg);
```

</td>
<td width="50%">

### 师兄代码
```cpp
// 含完整 tilt 计算（mode 0/1/2/手动）、clamp与发布
hydro_tilt_message_s hydro_tilt_message_msg{0};
// ... angle_simple / angle_complex / tilt_sp / tilt_output ...

// 推力分配与倾转通道
int32_t tilt_idx = _param_hy_tilt_idx.get();
if(tilt_idx >=1 && tilt_idx <= 8) {
    hydro_servos_msg.control[tilt_idx - 1] = tilt_output;
}

_hydro_tilt_message_pub.publish(hydro_tilt_message_msg);
```

</td>
</tr>
</table>

---

## 5) 与仿真可飞建议（按风险排序）

1. **高风险**：<mark>分配矩阵从 4x3 耦合模型切到 4x4 简化模型</mark>，`vzrt` 通道参与方式变化，直接影响 pitch/roll/yaw 执行器耦合。
2. **高风险**：倾转与 `hy_tilt_*` 功能被移除，实机姿态/速度耦合工况可能失稳。
3. **高风险**：`HY_ALLOCATE_MODE=1/2` 和手动增量混控逻辑被去掉，飞控面板参数语义变化。
4. **中风险**：`thrust_x` 非负修正去掉，边界工况可能出现单翼负推目标导致求解发散。
5. **中低风险**：优化器从牛顿法换为 WLM，收敛特性变化；需要在相同工况（含异常工况）对比轨迹。
