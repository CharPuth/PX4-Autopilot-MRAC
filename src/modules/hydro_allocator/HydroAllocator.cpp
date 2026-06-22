/****************************************************************************
 *
 *   Copyright (c) 2018 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "HydroAllocator.hpp"

#include <lib/matrix/matrix/math.hpp>

using namespace time_literals;
using namespace matrix;

/**
 * @brief 将 PX4 手动油门杆量映射到归一化推进器基础输出。
 *
 * @usage 手动直通和角速度手动模式中使用；输入范围通常为 [-1, 1]，输出为 [0, 1]。
 * @param throttle 遥控器油门杆量。
 * @return 归一化基础油门。
 */
static float manual_throttle_to_norm(float throttle)
{
	if (!PX4_ISFINITE(throttle)) {
		return 0.f;
	}

	return math::constrain((throttle + 1.f) * 0.5f, 0.f, 1.f);
}

/**
 * @brief 按参数配置的 1-based 通道号安全写入 actuator_motors。
 *
 * @usage 所有左右推进器输出写入前调用，避免 HY_RT*_IDX 配置错误造成数组越界。
 * @param msg actuator_motors 输出消息。
 * @param one_based_index QGC 参数中的 1-based 输出通道号。
 * @param value 要写入的归一化推进器输出。
 */
static void set_motor_output(actuator_motors_s &msg, int32_t one_based_index, float value)
{
	if ((one_based_index >= 1) && (one_based_index <= actuator_motors_s::NUM_CONTROLS)) {
		msg.control[one_based_index - 1] = math::constrain(value, 0.f, 1.f);
	}
}

/**
 * @brief 按参数配置的 1-based 通道号安全写入 actuator_servos。
 *
 * @usage 所有左右水翼舵机输出写入前调用，避免 HY_SV*_IDX 配置错误造成数组越界。
 * @param msg actuator_servos 输出消息。
 * @param one_based_index QGC 参数中的 1-based 输出通道号。
 * @param value 要写入的归一化舵机输出。
 */
static void set_servo_output(actuator_servos_s &msg, int32_t one_based_index, float value)
{
	if ((one_based_index >= 1) && (one_based_index <= actuator_servos_s::NUM_CONTROLS)) {
		msg.control[one_based_index - 1] = math::constrain(value, -1.f, 1.f);
	}
}

/**
 * @brief 将所有 hydro 执行器输出显式清零。
 *
 * @usage 导航状态不在允许的水下控制模式集合内时调用，作为保护输出；清零全部 actuator_motors
 *        和 actuator_servos 控制通道，而不只清零参数映射到的两个通道。
 * @param motors_msg 待清零的推进器输出消息。
 * @param servos_msg 待清零的舵机输出消息。
 * @param timestamp 当前发布时间戳，单位 us。
 * @return 无。
 */
static void zero_all_outputs(actuator_motors_s &motors_msg, actuator_servos_s &servos_msg, hrt_abstime timestamp)
{
	motors_msg.timestamp = timestamp;
	motors_msg.timestamp_sample = timestamp;
	servos_msg.timestamp = timestamp;
	servos_msg.timestamp_sample = timestamp;

	for (uint8_t i = 0; i < actuator_motors_s::NUM_CONTROLS; i++) {
		motors_msg.control[i] = 0.f;
	}

	for (uint8_t i = 0; i < actuator_servos_s::NUM_CONTROLS; i++) {
		servos_msg.control[i] = 0.f;
	}
}

/**
 * @brief 构造 HydroAllocator 模块对象。
 *
 * @usage 由 task_spawn() 调用；初始化模块基类、调度队列、性能计数器，并查找 HY_* 多实例参数句柄。
 * @param 无。
 * @return 无。
 */
HydroAllocator::HydroAllocator() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle"))
{
	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_RT%u_IDX", i);
		_param_handles.hy_rt_idx[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_SV%u_IDX", i);
		_param_handles.hy_sv_idx[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_VZRT%u_PIT_R", i);
		_param_handles.hy_vzrt_pit_r[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_VZRT%u_YAW_R", i);
		_param_handles.hy_vzrt_yaw_r[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_VZRT%u_ROL_R", i);
		_param_handles.hy_vzrt_rol_r[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_VXRT%u_PIT_R", i);
		_param_handles.hy_vxrt_pit_r[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_VXRT%u_YAW_R", i);
		_param_handles.hy_vxrt_yaw_r[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_VXRT%u_ROL_R", i);
		_param_handles.hy_vxrt_rol_r[i] = param_find(buffer);
	}
}

/**
 * @brief 析构 HydroAllocator 模块对象。
 *
 * @usage 模块退出或启动失败释放对象时调用；释放 perf 计数器。
 * @param 无。
 * @return 无。
 */
HydroAllocator::~HydroAllocator()
{
	perf_free(_loop_perf);
}

/**
 * @brief 初始化模块订阅回调。
 *
 * @usage task_spawn() 成功创建对象后调用；注册力矩和推力设定话题回调，让模块在新设定到来时被调度。
 * @param 无。
 * @return true 表示初始化成功，false 表示回调注册失败。
 */
bool
HydroAllocator::init()
{
	if (!_hydro_torque_setpoint_sub.registerCallback() || !_hydro_thrust_setpoint_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

/**
 * @brief 更新模块参数缓存。
 *
 * @usage Run() 每轮调用；当 parameter_update 更新或 force=true 时刷新 DEFINE_PARAMETERS，并读取多实例 HY_* 参数。
 * @param force 是否强制刷新 DEFINE_PARAMETERS。
 * @return 无。
 */
void
HydroAllocator::parameters_update(bool force)
{
	// 话题：parameter_update
	// 来源：PX4参数系统 / QGroundControl参数写入。
	// 作用：刷新HY_*参数，使执行器通道映射、限幅和模式增益跟随地面站修改。
	if (_parameter_update_sub.updated() || force) {
		// 清除本次参数更新通知
		parameter_update_s update;
		_parameter_update_sub.copy(&update);

		// 从参数存储区更新参数
		updateParams();
	}

	//更新多实例参数
	for (int i = 0; i < 2; ++i) {
		param_get(_param_handles.hy_rt_idx[i], &_params.hy_rt_idx[i]);
		param_get(_param_handles.hy_sv_idx[i], &_params.hy_sv_idx[i]);
		param_get(_param_handles.hy_vzrt_pit_r[i], &_params.hy_vzrt_pit_r[i]);
		param_get(_param_handles.hy_vzrt_yaw_r[i], &_params.hy_vzrt_yaw_r[i]);
		param_get(_param_handles.hy_vzrt_rol_r[i], &_params.hy_vzrt_rol_r[i]);
		param_get(_param_handles.hy_vxrt_pit_r[i], &_params.hy_vxrt_pit_r[i]);
		param_get(_param_handles.hy_vxrt_yaw_r[i], &_params.hy_vxrt_yaw_r[i]);
		param_get(_param_handles.hy_vxrt_rol_r[i], &_params.hy_vxrt_rol_r[i]);
	}
}

/**
 * @brief 计算单侧执行器的 Fx/Fz 残差。
 *
 * @usage optim() 中每次 LM 迭代调用；用于衡量当前 gamma/T 产生的模型力与目标力之间的差。
 * @param x 单侧执行器变量，x(0) 为水翼角 gamma(rad)，x(1) 为推进器推力 T(N)。
 * @param p 单侧优化参数，包含目标 Fx/Fz、速度平方、基准角和权重。
 * @return 二维残差向量，f_out(0) 为 Fx 残差，f_out(1) 为 Fz 残差，单位 N。
 */
// 使用加权 Levenberg-Marquardt 最优化求解器 (支持通道优先级)
Vector2f HydroAllocator::func(Vector2f x, NfParams p)
{
	float gamma = x(0);
	float T = x(1);

	Vector2f f_out;

	// qbar = 0.5 * rho * V^2 在外部为 _nf_params.v2
	float qbar = 0.5f * _param_hy_alt_speed.get() * _param_hy_alt_speed.get();
	// 但我们使用 p.v2（外部赋值）
	qbar = 0.5f * p.v2;

	// 升阻力计算（基于 matlab 模版）
	float f_Li = qbar * _param_hy_wing_kl.get() * _param_hy_wing_kl.get() * (p.alpha0 +
			gamma); // 注意：保留原有参数命名
	float f_Di = qbar * _param_hy_rt_max_thrust.get() * (_param_hy_th_max_gain.get() + (p.alpha0 + gamma) *
			(p.alpha0 + gamma));

	f_out(0) = p.Fx - (T * cosf(gamma) + f_Li * sinf(p.alpha0) - f_Di * cosf(p.alpha0));
	f_out(1) = p.Fz - (-T * sinf(gamma) - f_Li * cosf(p.alpha0) - f_Di * sinf(p.alpha0));

	return f_out;
}

/**
 * @brief 计算单侧残差函数的雅可比矩阵。
 *
 * @usage optim() 中每次 LM 迭代调用；用于构造加权海森矩阵和梯度。
 * @param x 单侧执行器变量，x(0) 为水翼角 gamma(rad)，x(1) 为推进器推力 T(N)。
 * @param p 单侧优化参数；其中 alpha0 和 v2 必须与 func() 使用的模型一致。
 * @return 2x2 雅可比矩阵，行对应 Fx/Fz 残差，列对应 gamma/T。
 */
SquareMatrix<float, 2> HydroAllocator::J_func(Vector2f x, NfParams p)
{
	float gamma = x(0);
	float T = x(1);

	SquareMatrix<float, 2> J;

	float qbar = 0.5f * p.v2;
	const float alpha = p.alpha0;
	const float alpha_eff = alpha + gamma;
	const float KL = _param_hy_wing_kl.get();
	const float KD = _param_hy_rt_max_thrust.get();
	const float dL_dgamma = qbar * KL * KL;
	const float dD_dgamma = 2.0f * qbar * KD * alpha_eff;

	// 残差模型的雅可比，必须和 func() 中的升阻力模型保持一致。
	J(0, 0) = T * sinf(gamma) - dL_dgamma * sinf(alpha) + dD_dgamma * cosf(alpha);
	J(0, 1) = -cosf(gamma);
	J(1, 0) = T * cosf(gamma) + dL_dgamma * cosf(alpha) + dD_dgamma * sinf(alpha);
	J(1, 1) = sinf(gamma);

	return J;
}

/**
 * @brief 由 gamma/T 反算单侧实际模型力。
 *
 * @usage Run() 在左右两侧 optim() 后调用；用于发布限幅后真实可实现力 thrust_xz_limited。
 * @param gamma 水翼角，单位 rad。
 * @param T 推进器推力，单位 N。
 * @param alpha0 当前俯仰角/基准入流角，单位 rad。
 * @param v2 来流速度平方 V^2。
 * @param Fx 输出纵向力，单位 N。
 * @param Fz 输出垂向力，单位 N。
 * @return 无。
 */
void HydroAllocator::calc_side_force(float gamma, float T, float alpha0, float v2, float &Fx, float &Fz)
{
	const float qbar = 0.5f * v2;
	const float alpha_eff = alpha0 + gamma;
	const float KL = _param_hy_wing_kl.get();
	const float KD = _param_hy_rt_max_thrust.get();

	const float f_Li = qbar * KL * KL * alpha_eff;
	const float f_Di = qbar * KD * (_param_hy_th_max_gain.get() + alpha_eff * alpha_eff);

	Fx = T * cosf(gamma) + f_Li * sinf(alpha0) - f_Di * cosf(alpha0);
	Fz = -T * sinf(gamma) - f_Li * cosf(alpha0) - f_Di * sinf(alpha0);
}

/**
 * @brief 用加权 LM 优化单侧水翼角和推进器推力。
 *
 * @usage Run() 对左、右两侧分别调用；输入初值通常为 0，函数内部迭代并原地写回解。
 * @param x_array 输入/输出数组，x_array[0] 为 gamma(rad)，x_array[1] 为 T(N)。
 * @param p 单侧优化参数，包含目标力、速度平方、基准角和残差权重。
 * @return 无。
 */
void HydroAllocator::optim(float x_array[2], NfParams p)
{
	Vector2f x(x_array);

	// 构造权重对角矩阵（只在迭代中使用，代码中直接用标量权重）
	float Wx = p.Wx;
	float Wz = p.Wz;

	// 阻尼因子
	float mu = 0.05f;

	for (int i = 0; i < 16; i++) {
		SquareMatrix<float, 2> J = J_func(x, p);
		Vector2f f_out = func(x, p);

		// 构造加权海森矩阵 H = J' * W * J + mu * I
		SquareMatrix<float, 2> H;
		H(0, 0) = J(0, 0) * Wx * J(0, 0) + J(1, 0) * Wz * J(1, 0) + mu;
		H(0, 1) = J(0, 0) * Wx * J(0, 1) + J(1, 0) * Wz * J(1, 1);
		H(1, 0) = J(0, 1) * Wx * J(0, 0) + J(1, 1) * Wz * J(1, 0);
		H(1, 1) = J(0, 1) * Wx * J(0, 1) + J(1, 1) * Wz * J(1, 1) + mu;

		// 加权梯度 g = J' * W * f
		Vector2f g;
		g(0) = J(0, 0) * Wx * f_out(0) + J(1, 0) * Wz * f_out(1);
		g(1) = J(0, 1) * Wx * f_out(0) + J(1, 1) * Wz * f_out(1);

		// 求解 delta_x = -H \ g
		SquareMatrix<float, 2> H_inv;

		if (!inv(H, H_inv)) {
			break;
		}

		Vector2f delta_x = - H_inv * g;

		if (delta_x.norm_squared() < 1e-12f) {
			break;
		}

		Vector2f x_new = x + delta_x;

		// 物理限幅：HY_WING_MAX_A 的参数单位为 rad，推进器限幅使用物理最大推力。
		const float wing_max_rad = _param_hy_wing_max_a.get();
		x_new(0) = math::constrain(x_new(0), -wing_max_rad, wing_max_rad);
		const float x1_max = _param_hy_rt_max_thrust.get();
		x_new(1) = math::constrain(x_new(1), 0.0f, x1_max);

		x = x_new;
	}

	x.copyTo(x_array);
}

/**
 * @brief 控制分配主循环。
 *
 * @usage 由 uORB 回调或 ScheduleDelayed() 触发；读取设定和状态，完成虚拟力分配、单侧非线性优化和执行器输出发布。
 * @param 无。
 * @return 无。
 */
void HydroAllocator::Run()
{
	if (should_exit()) {
		_hydro_torque_setpoint_sub.unregisterCallback();
		_hydro_thrust_setpoint_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);

	parameters_update();

	// 话题：hydro_torque_setpoint
	// 来源：闭环STAB流程中来自hydro_rate_control；手动/MRAC流程中hydro_pos_control也可能发布物理力矩。
	// 作用：期望机体系力矩[roll, pitch, yaw]，单位N*m；分配器将其映射为左右水下执行器需求。
	if (_hydro_torque_setpoint_sub.update(&_hydro_torque_setpoint_msg)) {
		;
	}

	// 话题：hydro_thrust_setpoint
	// 来源：hydro_rate_control或hydro_pos_control。
	// 作用：期望机体系力[Fx, Fy, Fz]，单位N；分配器使用Fx/Fz进行水下推进器和水翼分配。
	if (_hydro_thrust_setpoint_sub.update(&_hydro_thrust_setpoint_msg)) {
		;
	}

	// 话题：manual_control_setpoint
	// 来源：遥控器 / QGroundControl手动输入。
	// 作用：throttle/pitch用于手动直通、ACRO油门和STAB油门上限；aux通道用于控制水翼输出是否启用。
	_manual_control_setpoint_sub.copy(&_manual_control_setpoint);

	// 话题：vehicle_status
	// 来源：commander。
	// 作用：AUTO_MISSION触发手动直通；STAB触发闭环分配。其它模式立即清零所有执行器作为保护。
	_vehicle_status_sub.update(&_vehicle_status);

	hydro_allocate_message_s hydro_allocate_message_msg{0};
	// manual_mode按需求使用AUTO_MISSION触发；该模式完全绕过控制分配，遥控器直接变为执行器输出。
	const bool manual_mode = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
	// stabilized_mode对应自稳模式；控制分配正常工作，但油门杆限制推进器最大输出。
	const bool stabilized_mode = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB);
	const bool actuator_output_allowed = manual_mode || stabilized_mode; // 允许产生非零执行器输出的导航状态集合

	if (!actuator_output_allowed) {
		actuator_motors_s hydro_motors_msg{0};
		actuator_servos_s hydro_servos_msg{0};
		const hrt_abstime now = hrt_absolute_time();
		zero_all_outputs(hydro_motors_msg, hydro_servos_msg, now);

		_hydro_motors_pub.publish(hydro_motors_msg);
		_hydro_servos_pub.publish(hydro_servos_msg);

		hydro_allocate_message_msg.timestamp = now;
		_hydro_allocate_message_pub.publish(hydro_allocate_message_msg);

		ScheduleDelayed(100_ms);
		perf_end(_loop_perf);
		return;
	}

	// 话题：vehicle_attitude
	// 来源：估计器姿态输出。
	// 作用：使用当前俯仰角，将机体系期望力旋转到水翼分配所需坐标系。
	_vehicle_attitude_sub.copy(&_vehicle_attitude);
	Eulerf euler_angles(Quatf(_vehicle_attitude.q));
	const float theta = euler_angles.theta();

	if (manual_mode) {
		actuator_motors_s hydro_motors_msg{0};
		actuator_servos_s hydro_servos_msg{0};

		const hrt_abstime now = hrt_absolute_time();
		// yaw杆产生左右推进器差动：左电机=基础油门+yaw差动，右电机=基础油门-yaw差动。
		const float man_delta_motor = math::constrain(_manual_control_setpoint.yaw, -1.f, 1.f) *
					      _param_hy_alct_yaw_man.get();
		// roll杆产生左右舵机差动：左舵机=基础舵面+roll差动，右舵机=基础舵面-roll差动。
		const float man_delta_servo = math::constrain(_manual_control_setpoint.roll, -1.f, 1.f) *
					      _param_hy_alct_rol_man.get();
		// 油门杆产生左右推进器共同基础油门。
		const float man_manual_motor = manual_throttle_to_norm(_manual_control_setpoint.throttle) *
					       _param_hy_alct_mt_man.get();
		// pitch杆产生左右舵机共同基础舵面。
		const float man_manual_servo = math::constrain(_manual_control_setpoint.pitch, -1.f, 1.f) *
					       _param_hy_alct_sv_man.get();

		hydro_allocate_message_msg.man_delta_motor = man_delta_motor;
		hydro_allocate_message_msg.man_delta_servo = man_delta_servo;
		hydro_allocate_message_msg.man_manual_motor = man_manual_motor;
		hydro_allocate_message_msg.man_manual_servo = man_manual_servo;

		hydro_motors_msg.timestamp = now;
		hydro_motors_msg.timestamp_sample = _manual_control_setpoint.timestamp;
		set_motor_output(hydro_motors_msg, _params.hy_rt_idx[0], man_manual_motor + man_delta_motor);
		set_motor_output(hydro_motors_msg, _params.hy_rt_idx[1], man_manual_motor - man_delta_motor);

		hydro_servos_msg.timestamp = now;
		hydro_servos_msg.timestamp_sample = _manual_control_setpoint.timestamp;
		set_servo_output(hydro_servos_msg, _params.hy_sv_idx[0], man_manual_servo + man_delta_servo);
		set_servo_output(hydro_servos_msg, _params.hy_sv_idx[1], man_manual_servo - man_delta_servo);

		_hydro_motors_pub.publish(hydro_motors_msg);
		_hydro_servos_pub.publish(hydro_servos_msg);

		hydro_allocate_message_msg.timestamp = now;
		_hydro_allocate_message_pub.publish(hydro_allocate_message_msg);

		ScheduleDelayed(100_ms);
		perf_end(_loop_perf);
		return;
	}

	// ---------------- MATLAB分配逻辑移植 ----------------
	// 这里假设hydro_thrust_setpoint / hydro_torque_setpoint已经是物理量，单位分别为N和N*m。
	const float Fx_cmd = _hydro_thrust_setpoint_msg.xyz[0];
	const float Fz_cmd = _hydro_thrust_setpoint_msg.xyz[2];
	const float L_cmd = _hydro_torque_setpoint_msg.xyz[0];
	const float N_cmd = _hydro_torque_setpoint_msg.xyz[2];

	// 速度源选择：默认使用替代速度，可通过HY_SPEED_SELECT切换。
	float v2 = _param_hy_alt_speed.get() * _param_hy_alt_speed.get();

	if (_param_hy_speed_select.get() != 0) {
		debug_vect_s debug_vect_msg;

		// 话题：debug_vect
		// 来源：被选中的外部速度估计器 / 调试发布器。
		// 作用：当HY_SPEED_SELECT启用实测速度时，z字段携带V^2，用于水翼力计算。
		if (_debug_vect_sub.update(&debug_vect_msg)) {
			float real_v2 = debug_vect_msg.z;

			if (real_v2 < 1.0f) {
				real_v2 = 1.0f;        // 小于1时按照1来处理
			}

			v2 = real_v2;
		}
	}

	const float V = sqrtf(v2);
	(void)V;

	// 分配矩阵所需参数，来自当前机体的水下执行器力臂参数。
	const float yx1 = _params.hy_vxrt_yaw_r[0];
	const float yx2 = _params.hy_vxrt_yaw_r[1];
	const float yz1 = _params.hy_vzrt_rol_r[0];
	const float yz2 = _params.hy_vzrt_rol_r[1];

	Vector<float, 4> tau_cmd;
	tau_cmd(0) = Fx_cmd * cosf(theta) - Fz_cmd * sinf(theta);
	tau_cmd(1) = Fx_cmd * sinf(theta) + Fz_cmd * cosf(theta);
	tau_cmd(2) = L_cmd;
	tau_cmd(3) = N_cmd;

	const float X_cmd = tau_cmd(0);
	const float Z_cmd = tau_cmd(1);
	const float L_cmd_alloc = tau_cmd(2);
	const float N_cmd_alloc = tau_cmd(3);

	float Fxb1 = 0.f;
	float Fxb2 = 0.f;
	float Fzb1 = 0.f;
	float Fzb2 = 0.f;

	const float den_x = yx1 - yx2;
	const float den_z = yz1 - yz2;

	if (fabsf(den_x) < 1e-4f || fabsf(den_z) < 1e-4f) {
		if (_last_allocation_warn == 0 || hrt_elapsed_time(&_last_allocation_warn) > 1_s) {
			PX4_WARN("hydro allocation singular arms: den_x=%.4f den_z=%.4f", (double)den_x, (double)den_z);
			_last_allocation_warn = hrt_absolute_time();
		}

	} else {
		Fxb1 = -(N_cmd_alloc + yx2 * X_cmd) / den_x;
		Fxb2 = (N_cmd_alloc + yx1 * X_cmd) / den_x;
		Fzb1 = (L_cmd_alloc - yz2 * Z_cmd) / den_z;
		Fzb2 = (yz1 * Z_cmd - L_cmd_alloc) / den_z;
	}

	// 使用加权LM求解左右水翼的攻角和推力。
	_nf_params.alpha0 = theta;
	_nf_params.KL = _param_hy_wing_kl.get();
	_nf_params.v2 = v2;

	// 权重设置，保持MATLAB模型行为。
	if (Fx_cmd < 0.f) {
		_nf_params.Wx = 0.1f;
		_nf_params.Wz = 1000.0f;

	} else {
		_nf_params.Wx = 1.0f;
		_nf_params.Wz = 1.0f;
	}

	float x[2][2] = {
		{0.f, 0.f},
		{0.f, 0.f}
	};

	_nf_params.Fx = Fxb1;
	_nf_params.Fz = Fzb1;
	optim(x[0], _nf_params);

	_nf_params.Fx = Fxb2;
	_nf_params.Fz = Fzb2;
	optim(x[1], _nf_params);

	float Fx1_limited = 0.f;
	float Fz1_limited = 0.f;
	float Fx2_limited = 0.f;
	float Fz2_limited = 0.f;
	calc_side_force(x[0][0], x[0][1], theta, v2, Fx1_limited, Fz1_limited);
	calc_side_force(x[1][0], x[1][1], theta, v2, Fx2_limited, Fz2_limited);

	// 填充调试/反馈消息。
	hydro_allocate_message_msg.thrust_xz_control[0] = Fxb1;
	hydro_allocate_message_msg.thrust_xz_control[1] = Fzb1;
	hydro_allocate_message_msg.thrust_xz_control[2] = Fxb2;
	hydro_allocate_message_msg.thrust_xz_control[3] = Fzb2;
	hydro_allocate_message_msg.thrust_xz_limited[0] = Fx1_limited;
	hydro_allocate_message_msg.thrust_xz_limited[1] = Fz1_limited;
	hydro_allocate_message_msg.thrust_xz_limited[2] = Fx2_limited;
	hydro_allocate_message_msg.thrust_xz_limited[3] = Fz2_limited;
	hydro_allocate_message_msg.actuator_optimed[0] = x[0][0];
	hydro_allocate_message_msg.actuator_optimed[1] = x[1][0];
	hydro_allocate_message_msg.actuator_optimed[2] = x[0][1];
	hydro_allocate_message_msg.actuator_optimed[3] = x[1][1];

	// ---------------- 执行器输出：归一化并限幅 ----------------
	const float wing_max_rad = _param_hy_wing_max_a.get();
	x[0][0] = (wing_max_rad > 1e-6f) ? math::constrain(x[0][0] / wing_max_rad, -1.f, 1.f) : 0.f;
	x[1][0] = (wing_max_rad > 1e-6f) ? math::constrain(x[1][0] / wing_max_rad, -1.f, 1.f) : 0.f;

	const float rt_max_thrust = _param_hy_rt_max_thrust.get();
	x[0][1] = (rt_max_thrust > 1e-6f) ? math::constrain(x[0][1] / rt_max_thrust, 0.f, 1.f) : 0.f;
	x[1][1] = (rt_max_thrust > 1e-6f) ? math::constrain(x[1][1] / rt_max_thrust, 0.f, 1.f) : 0.f;

	actuator_motors_s hydro_motors_msg{0};
	actuator_servos_s hydro_servos_msg{0};

	hydro_motors_msg.timestamp = hrt_absolute_time();
	hydro_motors_msg.timestamp_sample = _hydro_thrust_setpoint_msg.timestamp_sample;
	hydro_servos_msg.timestamp = hrt_absolute_time();
	hydro_servos_msg.timestamp_sample = _hydro_torque_setpoint_msg.timestamp_sample;

	// 地面站参数：
	// HY_FOIL_AUX选择用于启用水翼输出的遥控辅助通道：
	//   0=禁用，1..6=aux1..aux6，7=固定-1，8=固定1。
	// HY_FOIL_AUXGAIN用于缩放或反向该启用通道。
	// HY_FOIL_THR是启用阈值；只有在手动类导航状态且通道值高于该阈值时才输出。
	float foil_aux;

	switch (_param_hy_foil_aux.get()) {
	case 0:
		foil_aux = 0;
		break;

	case 1:
		foil_aux = _manual_control_setpoint.aux1;
		break;

	case 2:
		foil_aux = _manual_control_setpoint.aux2;
		break;

	case 3:
		foil_aux = _manual_control_setpoint.aux3;
		break;

	case 4:
		foil_aux = _manual_control_setpoint.aux4;
		break;

	case 5:
		foil_aux = _manual_control_setpoint.aux5;
		break;

	case 6:
		foil_aux = _manual_control_setpoint.aux6;
		break;

	case 7:
		foil_aux = -1.0f;
		break;

	case 8:
		foil_aux = 1.0f;
		break;

	default:
		foil_aux = 0;
	}

	foil_aux *= _param_hy_foil_auxgain.get();

	if (foil_aux > _param_hy_foil_thr.get()) {

		// 非手动直通/非角速度手动模式：控制分配结果直接映射到左右推进器和左右水翼。
		float left_motor = x[0][1];
		float right_motor = x[1][1];

		// 自稳模式下，油门杆只限制推进器最大输出，不改变水翼分配结果。
		if (stabilized_mode) {
			const float throttle_limit = manual_throttle_to_norm(_manual_control_setpoint.throttle) *
						     _param_hy_alct_mt_man.get();
			left_motor = math::min(left_motor, throttle_limit);
			right_motor = math::min(right_motor, throttle_limit);
		}

		set_motor_output(hydro_motors_msg, _params.hy_rt_idx[0], left_motor);
		set_motor_output(hydro_motors_msg, _params.hy_rt_idx[1], right_motor);
		set_servo_output(hydro_servos_msg, _params.hy_sv_idx[0], x[0][0]);
		set_servo_output(hydro_servos_msg, _params.hy_sv_idx[1], x[1][0]);
	}

	// 话题：hydro_motors
	// 来源：本控制分配器。
	// 作用：向执行器输出链路发送归一化后的左右水下推进器指令。
	_hydro_motors_pub.publish(hydro_motors_msg);

	// 话题：hydro_servos
	// 来源：本控制分配器。
	// 作用：向执行器输出链路发送归一化后的左右水翼舵机指令。
	_hydro_servos_pub.publish(hydro_servos_msg);

	// 话题：hydro_allocate_message
	// 来源：本控制分配器。
	// 作用：发布虚拟力需求和优化后执行器状态，供调试以及hydro_pos_control残差/MRAC逻辑读取。
	hydro_allocate_message_msg.timestamp = hrt_absolute_time();
	_hydro_allocate_message_pub.publish(hydro_allocate_message_msg);

	// 备用调度，防止回调丢失后模块停止运行。
	ScheduleDelayed(100_ms);

	perf_end(_loop_perf);
}

/**
 * @brief 创建并启动 HydroAllocator 模块实例。
 *
 * @usage PX4 shell 执行 `hydro_allocator start` 时由 ModuleBase 调用。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return PX4_OK 表示启动成功，PX4_ERROR 表示启动失败。
 */
int HydroAllocator::task_spawn(int argc, char *argv[])
{
	HydroAllocator *instance = new HydroAllocator();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

/**
 * @brief 处理 HydroAllocator 自定义命令。
 *
 * @usage 当前模块没有自定义命令；收到未知命令时打印用法。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return print_usage() 的返回值。
 */
int HydroAllocator::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

/**
 * @brief 打印 HydroAllocator 模块用法。
 *
 * @usage 命令错误、help 或启动失败时调用。
 * @param reason 可选错误原因；不为空时先输出警告。
 * @return PX4_OK。
 */
int HydroAllocator::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
HydroAllocator.

)DESCR_STR");

	return 0;
}

/**
 * @brief HydroAllocator C 链接入口函数。
 *
 * @usage PX4 模块加载器通过符号 `hydro_allocator_main` 进入，再交给 ModuleBase::main() 处理 start/stop/status 等命令。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return ModuleBase::main() 的返回值。
 */
extern "C" __EXPORT int hydro_allocator_main(int argc, char *argv[])
{
	return HydroAllocator::main(argc, argv);
}
