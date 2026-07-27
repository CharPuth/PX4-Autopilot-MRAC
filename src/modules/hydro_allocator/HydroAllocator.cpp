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
		snprintf(buffer, sizeof(buffer), "HY_VZRT%u_ROL_R", i);
		_param_handles.hy_vzrt_rol_r[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_VXRT%u_YAW_R", i);
		_param_handles.hy_vxrt_yaw_r[i] = param_find(buffer);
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
 * @usage Run() 每轮调用；当 parameter_update 更新或 force=true 时刷新 DEFINE_PARAMETERS，并读取当前分配实际使用的多实例 HY_* 参数。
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
		param_get(_param_handles.hy_vzrt_rol_r[i], &_params.hy_vzrt_rol_r[i]);
		param_get(_param_handles.hy_vxrt_yaw_r[i], &_params.hy_vxrt_yaw_r[i]);
	}
}

/**
 * @brief 计算单侧执行器的 Fx/Fz 残差。
 *
 * @usage optim() 中每次 LM 迭代调用；用于衡量当前 gamma/T 产生的模型力与目标力之间的差。
 * @param x 单侧执行器变量，x(0) 为水翼角 gamma(rad)，x(1) 为推进器推力 T(N)。
 * @param p 单侧优化参数，包含目标 Fx/Fz、速度平方和基准角。
 * @return 二维残差向量，f_out(0) 为 Fx 残差，f_out(1) 为 Fz 残差，单位 N。
 */
Vector2f HydroAllocator::func(Vector2f x, NfParams p)
{
	float gamma = x(0);
	float T = x(1);

	Vector2f f_out;

	// 水动力动压 q = 0.5 * rho * V^2；V^2 由 hydro_velocity.speed_squared 提供，rho 由 QGC 配置。
	const float qbar = 0.5f * _param_hy_water_rho.get() * p.v2;
	const float alpha_eff = p.theta + gamma; // 水翼有效攻角，等于机体俯仰角与舵面偏角之和。

	// 升阻力计算（基于 matlab 模版）
	const float f_Li = qbar * _param_hy_wing_kl.get() * alpha_eff;
	const float f_Di = qbar * (_param_hy_wing_cd.get() +
				   _param_hy_wing_kd.get() * alpha_eff * alpha_eff);

	f_out(0) = p.Fx - (T * cosf(gamma) + f_Li * sinf(p.theta) - f_Di * cosf(p.theta));
	f_out(1) = p.Fz - (-T * sinf(gamma) - f_Li * cosf(p.theta) - f_Di * sinf(p.theta));

	return f_out;
}

/**
 * @brief 计算单侧残差函数的雅可比矩阵。
 *
 * @usage optim() 中每次 LM 迭代调用；用于构造海森矩阵近似和梯度。
 * @param x 单侧执行器变量，x(0) 为水翼角 gamma(rad)，x(1) 为推进器推力 T(N)。
 * @param p 单侧优化参数；其中 theta 和 v2 必须与 func() 使用的模型一致。
 * @return 2x2 雅可比矩阵，行对应 Fx/Fz 残差，列对应 gamma/T。
 */
SquareMatrix<float, 2> HydroAllocator::J_func(Vector2f x, NfParams p)
{
	float gamma = x(0);
	float T = x(1);

	SquareMatrix<float, 2> J;

	const float qbar = 0.5f * _param_hy_water_rho.get() * p.v2;
	const float alpha_eff = p.theta + gamma;
	const float KL = _param_hy_wing_kl.get();
	const float KD = _param_hy_wing_kd.get();

	// 残差模型的雅可比，必须和 func() 中的升阻力模型保持一致。
	J(0, 0) = -qbar * KL * sinf(p.theta) + 2 * qbar * KD * alpha_eff * cosf(p.theta) + T * sinf(gamma) ;
	J(0, 1) = -cosf(gamma);
	J(1, 0) = qbar * KL * cosf(p.theta) + 2 * qbar * KD * alpha_eff * sinf(p.theta) + T * cosf(gamma) ;
	J(1, 1) = sinf(gamma);

	return J;
}

/**
 * @brief 用 LM 优化单侧水翼角和推进器推力。
 *
 * @usage Run() 对左、右两侧分别调用；输入初值通常为 0，函数内部迭代并原地写回解。
 * @param x_array 输入/输出数组，x_array[0] 为 gamma(rad)，x_array[1] 为 T(N)。
 * @param p 单侧优化参数，包含目标力、速度平方和基准角。
 * @return 无。
 */
Vector2f HydroAllocator::optim(float x_array[2], NfParams p)
{
	Vector2f x(x_array);

	// 阻尼因子
	float mu = 0.05f;

	for (int i = 0; i < 16; i++) {
		// func(x, p) 的定义是：
		// f_out(0) = 目标 Fx - 当前 x 能产生的实际 Fx
		// f_out(1) = 目标 Fz - 当前 x 能产生的实际 Fz
		SquareMatrix<float, 2> J = J_func(x, p);
		Vector2f f_out = func(x, p);

		const float cost_old = f_out.norm_squared(); // 当前残差平方和。越小表示当前 x 越接近期望力。

		if (!PX4_ISFINITE(cost_old)) {
			break;
		}

		// 构造海森矩阵近似 H = J' * J + mu * I
		SquareMatrix<float, 2> H;
		H(0, 0) = J(0, 0) * J(0, 0) + J(1, 0) * J(1, 0) + mu;
		H(0, 1) = J(0, 0) * J(0, 1) + J(1, 0) * J(1, 1);
		H(1, 0) = J(0, 1) * J(0, 0) + J(1, 1) * J(1, 0);
		H(1, 1) = J(0, 1) * J(0, 1) + J(1, 1) * J(1, 1) + mu;

		// 梯度 g = J' * f
		Vector2f g;
		g(0) = J(0, 0) * f_out(0) + J(1, 0) * f_out(1);
		g(1) = J(0, 1) * f_out(0) + J(1, 1) * f_out(1);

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
		x_new(0) = math::constrain(x_new(0), -_param_hy_wing_lim_a.get(), _param_hy_wing_lim_a.get());
		float x1_max = math::constrain((_manual_control_setpoint.throttle + 1) * 0.5f, 0.f,
					       1.f) * _param_hy_max_thrust.get();
		x_new(1) = math::constrain(x_new(1), 0.0f, x1_max);

		const float cost_new = func(x_new, p).norm_squared();

		if (PX4_ISFINITE(cost_new) && cost_new < cost_old) {
			x = x_new;
			mu = math::constrain(mu * 0.5f, 1e-6f, 1e6f); // 成功后减小阻尼，让下一步更激进一些。

		} else {
			// 新解没有变好，拒绝更新。
			// 增大阻尼，让下一步更保守。
			mu = math::constrain(mu * 10.0f, 1e-6f, 1e6f);
		}
	}

	x.copyTo(x_array);

	// 优化结束后，必须用最终 x 重新计算一次残差。
	// 不能直接用循环里的 f_out，因为循环里的 f_out 对应的是某一轮旧 x。
	const Vector2f f_final = func(x, p);

	// func() 返回的是：
	//
	// f_final = target - actual
	Vector2f residual;
	residual(0) = f_final(0);
	residual(1) = f_final(1);

	return residual;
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
	// 来源：hydro_rate_control。
	// 作用：期望机体系力矩[roll, pitch, yaw]，单位N*m；分配器将其映射为左右水下执行器需求。
	_hydro_torque_setpoint_sub.update(&_hydro_torque_setpoint_msg);

	// 话题：hydro_thrust_setpoint
	// 来源：hydro_pos_control。
	// 作用：期望机体系力[Fx, Fy, Fz]，单位N；分配器使用Fx/Fz进行水下推进器和水翼分配。
	_hydro_thrust_setpoint_sub.update(&_hydro_thrust_setpoint_msg);

	// 话题：manual_control_setpoint
	// 来源：遥控器 / QGroundControl手动输入。
	// 作用：HY_ALLOCATE_MODE=1时直接生成执行器输出；正常分配时油门杆限制推进器最大推力。
	_manual_control_setpoint_sub.copy(&_manual_control_setpoint);

	// 话题：vehicle_status
	// 来源：commander。
	// 作用：只有 STAB 和 MANUAL 允许分配器产生非零输出，其它导航模式立即清零执行器。
	_vehicle_status_sub.update(&_vehicle_status);

	// 只有自稳和手动导航模式允许产生非零执行器输出。
	const bool navigation_output_allowed = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB)
					       || (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL);
	const int32_t allocate_mode = _param_hy_allocate_mode.get(); ///< 0 为正常物理分配，1 为遥控器直通。
	///< 非法参数值按禁止输出处理。
	const bool allocate_mode_valid = (allocate_mode == 0) || (allocate_mode == 1);

	const hrt_abstime now = hrt_absolute_time();

	if (!navigation_output_allowed || !allocate_mode_valid) {
		actuator_motors_s hydro_motors_msg{0};
		actuator_servos_s hydro_servos_msg{0};

		// 消息已零初始化；只更新时间戳即可保证所有通道输出为 0，且不会因错误通道参数发生数组越界。
		hydro_motors_msg.timestamp = now;
		hydro_motors_msg.timestamp_sample = now;
		hydro_servos_msg.timestamp = now;
		hydro_servos_msg.timestamp_sample = now;

		_hydro_motors_pub.publish(hydro_motors_msg);
		_hydro_servos_pub.publish(hydro_servos_msg);

		ScheduleDelayed(100_ms);
		perf_end(_loop_perf);
		return;
	}

	if (allocate_mode == 1) {
		// HY_ALLOCATE_MODE=1 时，无论当前是 STAB 还是 MANUAL，均绕过物理控制分配。
		actuator_motors_s hydro_motors_msg{0};
		actuator_servos_s hydro_servos_msg{0};
		hydro_motors_msg.timestamp = now;
		hydro_motors_msg.timestamp_sample = _manual_control_setpoint.timestamp;
		hydro_servos_msg.timestamp = now;
		hydro_servos_msg.timestamp_sample = _manual_control_setpoint.timestamp;

		// 油门杆的协议范围为 [-1, 1]，这里映射为推进器所需的 [0, 1] 基础油门；无效输入回落到 0。
		const float manual_base_motor = (_manual_control_setpoint.valid && PX4_ISFINITE(_manual_control_setpoint.throttle)) ?
						math::constrain((_manual_control_setpoint.throttle + 1.f) * 0.5f, 0.f, 1.f) : 0.f;
		// yaw杆产生左右推进器差动：左电机=基础油门+yaw差动，右电机=基础油门-yaw差动。
		const float manual_delta_motor = (_manual_control_setpoint.valid && PX4_ISFINITE(_manual_control_setpoint.yaw)) ?
						 math::constrain(_manual_control_setpoint.yaw, -1.f, 1.f) : 0.f;


		set_motor_output(hydro_motors_msg, _params.hy_rt_idx[0], manual_base_motor + manual_delta_motor);
		set_motor_output(hydro_motors_msg, _params.hy_rt_idx[1], manual_base_motor - manual_delta_motor);
		_hydro_motors_pub.publish(hydro_motors_msg);

		const float wing_max_rad = _param_hy_wing_max_a.get();  // 最大可实现舵角
		const float wing_lim_rad = _param_hy_wing_lim_a.get();  // 允许的最大舵角

		// pitch杆产生左右舵机共同基础舵面；无效输入使用中位 0。
		const float manual_base_servo = (_manual_control_setpoint.valid && PX4_ISFINITE(_manual_control_setpoint.pitch)) ?
						math::constrain(_manual_control_setpoint.pitch, -1.f, 1.f) : 0.f;
		// roll杆产生左右舵机差动：左舵机=基础舵面+roll差动，右舵机=基础舵面-roll差动。
		const float manual_delta_servo = (_manual_control_setpoint.valid && PX4_ISFINITE(_manual_control_setpoint.roll)) ?
						 math::constrain(_manual_control_setpoint.roll, -1.f, 1.f) : 0.f;
		const float left_servo = math::constrain(manual_base_servo + manual_delta_servo, -1.f,
					 1.f) * wing_lim_rad / wing_max_rad;
		const float right_servo = math::constrain(manual_base_servo - manual_delta_servo, -1.f,
					  1.f) * wing_lim_rad / wing_max_rad;

		set_servo_output(hydro_servos_msg, _params.hy_sv_idx[0], left_servo);
		set_servo_output(hydro_servos_msg, _params.hy_sv_idx[1], right_servo);
		_hydro_servos_pub.publish(hydro_servos_msg);

		ScheduleDelayed(100_ms);
		perf_end(_loop_perf);
		return;
	}

	// 话题：vehicle_attitude
	// 来源：估计器姿态输出。
	// 作用：HY_ALLOCATE_MODE=0时使用当前俯仰角，将机体系期望力旋转到水翼分配所需坐标系。
	_vehicle_attitude_sub.copy(&_vehicle_attitude);
	Eulerf euler_angles(Quatf(_vehicle_attitude.q));
	const float theta = euler_angles.theta();

	// ---------------- MATLAB分配逻辑移植 ----------------
	// 这里假设hydro_thrust_setpoint / hydro_torque_setpoint已经是物理量，单位分别为N和N*m。
	const float Fx_cmd = _hydro_thrust_setpoint_msg.xyz[0];
	const float Fz_cmd = _hydro_thrust_setpoint_msg.xyz[2];
	const float L_cmd = _hydro_torque_setpoint_msg.xyz[0];
	const float N_cmd = _hydro_torque_setpoint_msg.xyz[2];

	// 话题：hydro_velocity
	// 来源：hydro_pos_control。
	// 作用：speed_squared携带V^2，用于水翼力计算。
	_hydro_velocity_sub.update(&_hydro_velocity_msg);
	const float v2 = _hydro_velocity_msg.speed_squared;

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
		Fxb1 = -(tau_cmd(3) + yx2 * tau_cmd(0)) / den_x;
		Fxb2 = (tau_cmd(3) + yx1 * tau_cmd(0)) / den_x;
		Fzb1 = (tau_cmd(2) - yz2 * tau_cmd(1)) / den_z;
		Fzb2 = (yz1 * tau_cmd(1) - tau_cmd(2)) / den_z;
	}

	// 使用 LM 求解左右水翼的攻角和推力。
	_nf_params.theta = theta;
	_nf_params.v2 = v2;

	float x[2][2] = {
		{0.f, 0.f},
		{0.f, 0.f}
	};

	_nf_params.Fx = Fxb1;
	_nf_params.Fz = Fzb1;
	Vector2f residual_left = optim(x[0], _nf_params);

	_nf_params.Fx = Fxb2;
	_nf_params.Fz = Fzb2;
	Vector2f residual_right = optim(x[1], _nf_params);

	const float residual_fx = (residual_left(0) + residual_right(0)) * cosf(theta) +
				  (residual_left(1) + residual_right(1)) * sinf(theta);
	const float residual_fz = -(residual_left(0) + residual_right(0)) * sinf(theta) +
				  (residual_left(1) + residual_right(1)) * cosf(theta);

	hydro_allocation_residual_s hydro_allocation_residual_msg{0};

	hydro_allocation_residual_msg.residual_fx = residual_fx;
	hydro_allocation_residual_msg.residual_fz = residual_fz;
	hydro_allocation_residual_msg.fx_cmd = Fx_cmd;
	hydro_allocation_residual_msg.fz_cmd = Fz_cmd;

	// ---------------- 执行器输出：归一化并限幅 ----------------
	const float wing_max_rad = _param_hy_wing_max_a.get();
	x[0][0] = (wing_max_rad > 1e-6f) ? math::constrain(x[0][0] / wing_max_rad, -1.f, 1.f) : 0.f;
	x[1][0] = (wing_max_rad > 1e-6f) ? math::constrain(x[1][0] / wing_max_rad, -1.f, 1.f) : 0.f;

	const float max_thrust = _param_hy_max_thrust.get(); ///< 单推进器归一化所用的物理推力上限，单位 N。
	x[0][1] = (max_thrust > 1e-6f) ? math::constrain(x[0][1] / max_thrust, 0.f, 1.f) : 0.f;
	x[1][1] = (max_thrust > 1e-6f) ? math::constrain(x[1][1] / max_thrust, 0.f, 1.f) : 0.f;

	actuator_motors_s hydro_motors_msg{0};
	actuator_servos_s hydro_servos_msg{0};

	hydro_motors_msg.timestamp = now;
	hydro_motors_msg.timestamp_sample = _hydro_thrust_setpoint_msg.timestamp_sample;
	hydro_servos_msg.timestamp = now;
	hydro_servos_msg.timestamp_sample = _hydro_torque_setpoint_msg.timestamp_sample;

	// HY_ALLOCATE_MODE=0 时，STAB 和 MANUAL 都发布正常物理分配结果。
	set_motor_output(hydro_motors_msg, _params.hy_rt_idx[0], x[0][1]);
	set_motor_output(hydro_motors_msg, _params.hy_rt_idx[1], x[1][1]);
	set_servo_output(hydro_servos_msg, _params.hy_sv_idx[0], x[0][0]);
	set_servo_output(hydro_servos_msg, _params.hy_sv_idx[1], x[1][0]);

	// 话题：hydro_motors
	// 来源：本控制分配器。
	// 作用：向执行器输出链路发送归一化后的左右水下推进器指令。
	_hydro_motors_pub.publish(hydro_motors_msg);

	// 话题：hydro_servos
	// 来源：本控制分配器。
	// 作用：向执行器输出链路发送归一化后的左右水翼舵机指令。
	_hydro_servos_pub.publish(hydro_servos_msg);

	hydro_allocation_residual_msg.timestamp = hrt_absolute_time();
	_hydro_allocation_residual_pub.publish(hydro_allocation_residual_msg);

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
