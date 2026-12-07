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

static constexpr int JOINT_MAX_ITERATIONS = 8; ///< 模式1单周期最多执行的四维 LM 迭代次数。
static constexpr int JOINT_LINE_SEARCH_STEPS = 5; ///< 每次四维 LM 更新最多尝试的回溯步数。
static constexpr float JOINT_INITIAL_DAMPING = 0.05f; ///< 归一化四维 LM 的初始阻尼。
static constexpr float JOINT_MIN_SCALE = 1e-3f; ///< 残差和变量归一化尺度的最小正值。
static constexpr float TOTAL_THRUST_FACTOR =
	2.f; ///< 左右两台推进器总力上限相对单电机 HY_MAX_THRUST 的倍数。

static constexpr hrt_abstime VELOCITY_REFRESH_TIMEOUT =
	500_ms; ///< 尾翼允许使用的 hydro_velocity 最大消息年龄。

// HY_ALLOCATE_MODE=2 直接写入 actuator_servos 的 1-based torque 通道号，并由 QGC 决定逻辑通道到物理接口的映射。
static constexpr int32_t MANUAL_TORQUE1_OUTPUT_INDEX = 1;
static constexpr int32_t MANUAL_TORQUE2_OUTPUT_INDEX = 2;
static constexpr int32_t MANUAL_TORQUE4_OUTPUT_INDEX = 4;
static constexpr int32_t MANUAL_TORQUE5_OUTPUT_INDEX = 5;
static constexpr int32_t MANUAL_TORQUE6_OUTPUT_INDEX = 6;
static constexpr int32_t MANUAL_TORQUE7_OUTPUT_INDEX = 7;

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
 * @brief 功能：校验遥控器单通道输入并转换为安全的归一化 torque 指令。
 * @param manual_input_valid manual_control_setpoint 是否有效。
 * @param channel_value 遥控器通道原始归一化输入，期望范围 [-1, 1]。
 * @return 有效且有限时返回限幅后的通道值，否则返回 0。
 * @usage HY_ALLOCATE_MODE=2 将 roll、pitch、yaw、throttle、aux1 和 aux2 转换为 torque 目标前调用。
 */
static float manual_torque_command(bool manual_input_valid, float channel_value)
{
	return manual_input_valid && PX4_ISFINITE(channel_value) ?
	       math::constrain(channel_value, -1.f, 1.f) : 0.f;
}

/**
 * @brief 功能：将带有遥控器中位误差的辅助通道量化为三个折叠位置目标。
 * @param manual_input_valid manual_control_setpoint 是否有效。
 * @param channel_value aux3 或 aux4 的归一化输入。
 * @return 输入大于0.5时返回1，小于-0.5时返回-1，其余返回0。
 * @usage HY_ALLOCATE_MODE=2 生成机翼和水翼折叠舵机目标，保证中位附近的小偏差仍对应PWM 1500。
 */
static float manual_three_position_target(bool manual_input_valid, float channel_value)
{
	if (!manual_input_valid || !PX4_ISFINITE(channel_value)) {
		return 0.f;
	}

	if (channel_value > 0.5f) {
		return 1.f;
	}

	if (channel_value < -0.5f) {
		return -1.f;
	}

	return 0.f;
}

/**
 * @brief 功能：按固定归一化增量将折叠舵机当前指令推进到三位置目标。
 * @param current_command 当前发布的归一化舵机指令，范围 [-1, 1]。
 * @param target_command aux3/aux4 选择的目标位置，-1、0、1 分别对应三个定点。
 * @param command_increment 每次 HydroAllocator 更新允许变化的最大归一化增量。
 * @return 向目标推进一步后的归一化指令，范围 [-1, 1]。
 * @usage HY_ALLOCATE_MODE=2 每周期更新PF8/PF9的折叠指令；增量越大，到达目标的周期数越少。
 */
static float advance_fold_servo_command(float current_command, float target_command, float command_increment)
{
	const float safe_current = PX4_ISFINITE(current_command) ?
				   math::constrain(current_command, -1.f, 1.f) : 0.f;
	const float safe_target = PX4_ISFINITE(target_command) ?
				  math::constrain(target_command, -1.f, 1.f) : 0.f;
	const float safe_increment = PX4_ISFINITE(command_increment) ?
				     math::constrain(command_increment, 0.f, 1.f) : 0.f;
	const float remaining_command = safe_target - safe_current; ///< 本周期前距离目标位置的剩余归一化行程。

	return safe_current + math::constrain(remaining_command, -safe_increment, safe_increment);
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
		snprintf(buffer, sizeof(buffer), "HY_RT%d_IDX", i);
		_param_handles.hy_rt_idx[i] = param_find(buffer);
	}

	for (int i = 0; i < 3; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_SV%d_IDX", i);
		_param_handles.hy_sv_idx[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_VZRT%d_ROL_R", i);
		_param_handles.hy_vzrt_rol_r[i] = param_find(buffer);
	}

	for (int i = 0; i < 2; ++i) {
		char buffer[17];
		snprintf(buffer, sizeof(buffer), "HY_VXRT%d_YAW_R", i);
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
		// 力臂、模型或限幅改变后，旧物理解不再对应当前模型；下一周期必须重新初始化。
		_legacy_solution_valid = false;
		_joint_solution_valid = false;
	}

	//更新多实例参数
	for (int i = 0; i < 2; ++i) {
		param_get(_param_handles.hy_rt_idx[i], &_params.hy_rt_idx[i]);
		param_get(_param_handles.hy_vzrt_rol_r[i], &_params.hy_vzrt_rol_r[i]);
		param_get(_param_handles.hy_vxrt_yaw_r[i], &_params.hy_vxrt_yaw_r[i]);
	}

	for (int i = 0; i < 3; ++i) {
		param_get(_param_handles.hy_sv_idx[i], &_params.hy_sv_idx[i]);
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
	const float wing_square = _param_hy_wing_square.get(); // 单个水翼的参考面积，单位 m^2。
	const float alpha_eff = p.theta + gamma; // 水翼有效攻角，等于机体俯仰角与舵面偏角之和。

	// 升阻力计算（基于 matlab 模版）
	const float f_Li = qbar * wing_square * _param_hy_wing_kl.get() * alpha_eff;
	const float f_Di = qbar * wing_square * (_param_hy_wing_cd.get() +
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
	const float wing_square = _param_hy_wing_square.get(); // 单个水翼的参考面积，单位 m^2。
	const float alpha_eff = p.theta + gamma;
	const float KL = _param_hy_wing_kl.get();
	const float KD = _param_hy_wing_kd.get();

	// 残差模型的雅可比，必须和 func() 中的升阻力模型保持一致。
	J(0, 0) = -qbar * wing_square * KL * sinf(p.theta)
		  + 2.f * qbar * wing_square * KD * alpha_eff * cosf(p.theta) + T * sinf(gamma);
	J(0, 1) = -cosf(gamma);
	J(1, 0) = qbar * wing_square * KL * cosf(p.theta)
		  + 2.f * qbar * wing_square * KD * alpha_eff * sinf(p.theta) + T * cosf(gamma);
	J(1, 1) = sinf(gamma);

	return J;
}

/**
 * @brief 用 LM 优化单侧水翼角和推进器推力。
 *
 * @usage allocate_legacy() 对左、右两侧分别调用；输入上一帧解，函数先按当前推力边界投影再迭代并原地写回。
 * @param x_array 输入/输出数组，x_array[0] 为 gamma(rad)，x_array[1] 为 T(N)。
 * @param p 单侧优化参数，包含目标力、速度平方和基准角。
 * @param thrust_limit 单推进器约束上限；电机关闭时为 0，启动后为 HY_THR_MAX*HY_MAX_THRUST，单位 N。
 * @return 最终解对应的二维残差 [Fx_error,Fz_error]，单位 N。
 */
Vector2f HydroAllocator::optim(float x_array[2], NfParams p, float thrust_limit)
{
	Vector2f x(x_array);
	const float wing_limit = fmaxf(fabsf(_param_hy_wing_lim_a.get()), 0.f);
	const float bounded_thrust_limit = fmaxf(thrust_limit, 0.f);

	// 热启动解必须先投影到当前推力边界；停机重启或参数变化后不能从越界推力计算梯度。
	x(0) = math::constrain(x(0), -wing_limit, wing_limit);
	x(1) = math::constrain(x(1), 0.f, bounded_thrust_limit);

	// 阻尼因子
	float mu = 0.05f;

	for (int i = 0; i < 12; i++) {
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
		x_new(0) = math::constrain(x_new(0), -wing_limit, wing_limit);
		x_new(1) = math::constrain(x_new(1), 0.f, bounded_thrust_limit);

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
 * @brief 执行模式0的现有控制分配方法。
 *
 * @usage Run() 在 HY_ALLOCATE_MODE=0 时调用；本函数只封装原有闭式虚拟力拆分和左右二维 LM。
 * @param input 自动分配公共输入，target 顺序为 [模型坐标Fx,模型坐标Fz,L,N]。
 * @return 左右物理执行器解和模型坐标系 Fx/Fz 残差。
 */
HydroAllocator::AutomaticAllocationResult
HydroAllocator::allocate_legacy(const AutomaticAllocationInput &input)
{
	AutomaticAllocationResult result{};
	float side_fx[2] {};
	float side_fz[2] {};

	const float yaw_arm_difference = _params.hy_vxrt_yaw_r[0] - _params.hy_vxrt_yaw_r[1];
	const float roll_arm_difference = _params.hy_vzrt_rol_r[0] - _params.hy_vzrt_rol_r[1];

	if (fabsf(yaw_arm_difference) < 1e-4f || fabsf(roll_arm_difference) < 1e-4f) {
		if (_last_allocation_warn == 0 || hrt_elapsed_time(&_last_allocation_warn) > 1_s) {
			PX4_WARN("hydro allocation singular arms: den_x=%.4f den_z=%.4f",
				 (double)yaw_arm_difference, (double)roll_arm_difference);
			_last_allocation_warn = hrt_absolute_time();
		}

	} else {
		// 保持模式0原有符号约定和闭式拆分，不在此路径加入模式1的联合权重或约束策略。
		side_fx[0] = (input.target(3) - _params.hy_vxrt_yaw_r[1] * input.target(0)) / yaw_arm_difference;
		side_fx[1] = (-input.target(3) + _params.hy_vxrt_yaw_r[0] * input.target(0)) / yaw_arm_difference;
		side_fz[0] = (input.target(2) - _params.hy_vzrt_rol_r[1] * input.target(1)) / roll_arm_difference;
		side_fz[1] = (_params.hy_vzrt_rol_r[0] * input.target(1) - input.target(2)) / roll_arm_difference;
	}

	_nf_params.theta = input.theta;
	_nf_params.v2 = input.v2;

	if (!_legacy_solution_valid) {
		_legacy_solution[0][0] = 0.f;
		_legacy_solution[0][1] = input.target(0) / 2.f;
		_legacy_solution[1][0] = 0.f;
		_legacy_solution[1][1] = input.target(0) / 2.f;
	}

	_nf_params.Fx = side_fx[0];
	_nf_params.Fz = side_fz[0];
	const Vector2f residual_left = optim(_legacy_solution[0], _nf_params, input.thrust_limit);

	_nf_params.Fx = side_fx[1];
	_nf_params.Fz = side_fz[1];
	const Vector2f residual_right = optim(_legacy_solution[1], _nf_params, input.thrust_limit);

	result.gamma[0] = _legacy_solution[0][0];
	result.thrust[0] = _legacy_solution[0][1];
	result.gamma[1] = _legacy_solution[1][0];
	result.thrust[1] = _legacy_solution[1][1];
	result.residual_model_fx = residual_left(0) + residual_right(0);
	result.residual_model_fz = residual_left(1) + residual_right(1);
	_legacy_solution_valid = PX4_ISFINITE(result.gamma[0]) && PX4_ISFINITE(result.thrust[0])
				 && PX4_ISFINITE(result.gamma[1]) && PX4_ISFINITE(result.thrust[1])
				 && residual_left.isAllFinite() && residual_right.isAllFinite();

	if (!_legacy_solution_valid) {
		result = AutomaticAllocationResult{};
	}

	return result;
}

/**
 * @brief 计算四维变量产生的 [Fx,Fz,L,N] 及其解析雅可比。
 *
 * @usage allocate_joint() 每次迭代调用；jacobian_output=nullptr 时只评估实际输出。
 * @param x 四维物理变量 [gamma1,T1,gamma2,T2]。
 * @param input 当前目标以外的模型工作点参数。
 * @param output 输出参数，返回实际 [Fx,Fz,L,N]。
 * @param jacobian_output 可选输出参数，返回 actual output 对 x 的解析雅可比。
 * @return 无。
 */
void HydroAllocator::evaluate_joint_model(const Vector4f &x, const AutomaticAllocationInput &input, Vector4f &output,
		SquareMatrix<float, 4> *jacobian_output)
{
	float side_fx[2] {};
	float side_fz[2] {};
	float dfx_dgamma[2] {};
	float dfx_dthrust[2] {};
	float dfz_dgamma[2] {};
	float dfz_dthrust[2] {};

	const float qbar = 0.5f * _param_hy_water_rho.get() * input.v2;
	const float wing_square = _param_hy_wing_square.get(); // 单个水翼的参考面积，单位 m^2。
	const float lift_coefficient = _param_hy_wing_kl.get();
	const float drag_quadratic_coefficient = _param_hy_wing_kd.get();
	const float sin_theta = sinf(input.theta);
	const float cos_theta = cosf(input.theta);

	for (int side = 0; side < 2; ++side) {
		const int gamma_index = side * 2;
		const int thrust_index = gamma_index + 1;
		const float gamma = x(gamma_index);
		const float thrust = x(thrust_index);
		const float alpha_effective = input.theta + gamma;
		const float lift = qbar * wing_square * lift_coefficient * alpha_effective;
		const float drag = qbar * wing_square * (_param_hy_wing_cd.get()
				   + drag_quadratic_coefficient * alpha_effective * alpha_effective);

		side_fx[side] = thrust * cosf(gamma) + lift * sin_theta - drag * cos_theta;
		side_fz[side] = -thrust * sinf(gamma) - lift * cos_theta - drag * sin_theta;

		// 下列四项是单侧实际力对物理变量 gamma/T 的解析导数；联合残差雅可比会在后续统一取负号。
		dfx_dgamma[side] = -thrust * sinf(gamma) + qbar * wing_square * lift_coefficient * sin_theta
				   - 2.f * qbar * wing_square * drag_quadratic_coefficient * alpha_effective * cos_theta;
		dfx_dthrust[side] = cosf(gamma);
		dfz_dgamma[side] = -thrust * cosf(gamma) - qbar * wing_square * lift_coefficient * cos_theta
				   - 2.f * qbar * wing_square * drag_quadratic_coefficient * alpha_effective * sin_theta;
		dfz_dthrust[side] = -sinf(gamma);
	}

	output(0) = side_fx[0] + side_fx[1];
	output(1) = side_fz[0] + side_fz[1];
	output(2) = _params.hy_vzrt_rol_r[0] * side_fz[0] + _params.hy_vzrt_rol_r[1] * side_fz[1];
	// 模式0闭式公式隐含 N=yaw_arm_1*Fx_1+yaw_arm_2*Fx_2，模式1必须保持相同轴向约定。
	output(3) = _params.hy_vxrt_yaw_r[0] * side_fx[0] + _params.hy_vxrt_yaw_r[1] * side_fx[1];

	if (jacobian_output != nullptr) {
		jacobian_output->setZero();

		for (int side = 0; side < 2; ++side) {
			const int gamma_index = side * 2;
			const int thrust_index = gamma_index + 1;
			const float roll_arm = _params.hy_vzrt_rol_r[side];
			const float yaw_arm = _params.hy_vxrt_yaw_r[side];

			(*jacobian_output)(0, gamma_index) = dfx_dgamma[side];
			(*jacobian_output)(0, thrust_index) = dfx_dthrust[side];
			(*jacobian_output)(1, gamma_index) = dfz_dgamma[side];
			(*jacobian_output)(1, thrust_index) = dfz_dthrust[side];
			(*jacobian_output)(2, gamma_index) = roll_arm * dfz_dgamma[side];
			(*jacobian_output)(2, thrust_index) = roll_arm * dfz_dthrust[side];
			(*jacobian_output)(3, gamma_index) = yaw_arm * dfx_dgamma[side];
			(*jacobian_output)(3, thrust_index) = yaw_arm * dfx_dthrust[side];
		}
	}
}

/**
 * @brief 计算归一化联合残差及其解析雅可比。
 *
 * @usage allocate_joint() 构造四维 LM 的代价、梯度和近似海森矩阵时调用。
 * @param x 四维物理变量 [gamma1,T1,gamma2,T2]。
 * @param input 当前联合分配输入。
 * @param residual_scale [Fx,Fz,L,N] 的正数物理归一化尺度。
 * @param jacobian_residual 可选输出参数，返回 residual 对物理变量的雅可比。
 * @return 归一化残差 (target-actual)/scale。
 */
Vector4f HydroAllocator::calculate_joint_residual(const Vector4f &x, const AutomaticAllocationInput &input,
		const Vector4f &residual_scale, SquareMatrix<float, 4> *jacobian_residual)
{
	Vector4f actual_output;
	SquareMatrix<float, 4> actual_jacobian;
	evaluate_joint_model(x, input, actual_output, jacobian_residual != nullptr ? &actual_jacobian : nullptr);

	Vector4f residual;

	for (int row = 0; row < 4; ++row) {
		const float scale = fmaxf(residual_scale(row), JOINT_MIN_SCALE);
		residual(row) = (input.target(row) - actual_output(row)) / scale;

		if (jacobian_residual != nullptr) {
			for (int column = 0; column < 4; ++column) {
				(*jacobian_residual)(row, column) = -actual_jacobian(row, column) / scale;
			}
		}
	}

	return residual;
}

/**
 * @brief 将四维联合变量投影到当前执行器盒约束内。
 *
 * @usage 模式1初始化以及每个回溯候选步生成后调用。
 * @param x 输入/输出物理变量 [gamma1,T1,gamma2,T2]。
 * @param wing_limit 单侧水翼绝对角度上限，单位 rad。
 * @param thrust_limit 单推进器推力上限，单位 N。
 * @return 无。
 */
void HydroAllocator::constrain_joint_solution(Vector4f &x, float wing_limit, float thrust_limit)
{
	const float bounded_wing_limit = fmaxf(wing_limit, 0.f);
	const float bounded_thrust_limit = fmaxf(thrust_limit, 0.f);

	for (int side = 0; side < 2; ++side) {
		const int gamma_index = side * 2;
		const int thrust_index = gamma_index + 1;
		x(gamma_index) = math::constrain(x(gamma_index), -bounded_wing_limit, bounded_wing_limit);
		x(thrust_index) = math::constrain(x(thrust_index), 0.f, bounded_thrust_limit);
	}
}

/**
 * @brief 为四维联合求解构造非零、物理可解释的初值。
 *
 * @usage 第一次进入模式1或上一帧联合解失效时调用。
 * @param input 当前联合分配输入。
 * @param wing_limit 当前允许的单侧水翼绝对角度上限，单位 rad。
 * @return 受约束的物理变量初值 [gamma1,T1,gamma2,T2]。
 */
Vector4f HydroAllocator::initialize_joint_solution(const AutomaticAllocationInput &input, float wing_limit)
{
	float side_fx[2] {0.5f * input.target(0), 0.5f * input.target(0)};
	float side_fz[2] {0.5f * input.target(1), 0.5f * input.target(1)};
	const float yaw_arm_difference = _params.hy_vxrt_yaw_r[0] - _params.hy_vxrt_yaw_r[1];
	const float roll_arm_difference = _params.hy_vzrt_rol_r[0] - _params.hy_vzrt_rol_r[1];

	if (fabsf(yaw_arm_difference) >= 1e-4f) {
		side_fx[0] = (input.target(3) - _params.hy_vxrt_yaw_r[1] * input.target(0)) / yaw_arm_difference;
		side_fx[1] = (-input.target(3) + _params.hy_vxrt_yaw_r[0] * input.target(0)) / yaw_arm_difference;
	}

	if (fabsf(roll_arm_difference) >= 1e-4f) {
		side_fz[0] = (input.target(2) - _params.hy_vzrt_rol_r[1] * input.target(1)) / roll_arm_difference;
		side_fz[1] = (_params.hy_vzrt_rol_r[0] * input.target(1) - input.target(2)) / roll_arm_difference;
	}

	Vector4f initial_solution;

	for (int side = 0; side < 2; ++side) {
		const int gamma_index = side * 2;
		const int thrust_index = gamma_index + 1;
		// 忽略水翼升阻力构造几何初值；非零 T 使低速时 gamma 列不再从 [0,0] 冷启动为零。
		initial_solution(gamma_index) = atan2f(-side_fz[side], side_fx[side]);
		initial_solution(thrust_index) = sqrtf(side_fx[side] * side_fx[side] + side_fz[side] * side_fz[side]);
	}

	if (!initial_solution.isAllFinite()) {
		initial_solution.setZero();
	}

	constrain_joint_solution(initial_solution, wing_limit, input.thrust_limit);
	return initial_solution;
}

/**
 * @brief 计算四轴联合残差的物理归一化尺度。
 *
 * @usage allocate_joint() 调用，避免不同单位和力臂量级直接进入同一个平方和。
 * @param input 当前联合输入；推力上限用于在物理参数异常时提供有限的尺度回退。
 * @return [Fx,Fz,L,N] 对应的正数尺度。
 */
Vector4f HydroAllocator::calculate_joint_residual_scale(const AutomaticAllocationInput &input)
{
	const float configured_max_thrust = fabsf(_param_hy_max_thrust.get());
	const float thrust_scale = fmaxf(configured_max_thrust, fmaxf(input.thrust_limit, 1.f));
	const float roll_arm_scale = fabsf(_params.hy_vzrt_rol_r[0]) + fabsf(_params.hy_vzrt_rol_r[1]);

	// 推进器只能产生非负纵向力；yaw 正负能力分别由位于机体中心两侧的力臂集合决定。
	const float positive_yaw_gain = fmaxf(_params.hy_vxrt_yaw_r[0], 0.f)
					+ fmaxf(_params.hy_vxrt_yaw_r[1], 0.f);
	const float negative_yaw_gain = fmaxf(-_params.hy_vxrt_yaw_r[0], 0.f)
					+ fmaxf(-_params.hy_vxrt_yaw_r[1], 0.f);
	const float yaw_arm_scale = fmaxf(positive_yaw_gain, negative_yaw_gain);

	Vector4f residual_scale;
	// Fx/Fz 的满推力尺度必须使用左右两台推进器合计能力，而 HY_MAX_THRUST 只描述单台电机。
	residual_scale(0) = fmaxf(TOTAL_THRUST_FACTOR * thrust_scale, 1.f);
	residual_scale(1) = fmaxf(TOTAL_THRUST_FACTOR * thrust_scale, 1.f);
	residual_scale(2) = fmaxf(thrust_scale * roll_arm_scale, 0.1f);
	residual_scale(3) = fmaxf(thrust_scale * yaw_arm_scale, 0.1f);
	return residual_scale;
}

/**
 * @brief 执行模式1的四维联合有约束控制分配。
 *
 * @usage Run() 在 HY_ALLOCATE_MODE=1 时调用；使用热启动、解析雅可比、阻尼和回溯完成盒约束 LM。
 * @param input 自动分配公共输入，target 顺序为 [模型坐标Fx,模型坐标Fz,L,N]。
 * @return 左右物理执行器解和模型坐标系 Fx/Fz 残差。
 */
HydroAllocator::AutomaticAllocationResult
HydroAllocator::allocate_joint(const AutomaticAllocationInput &input)
{
	AutomaticAllocationResult result{};

	if (!input.target.isAllFinite() || !PX4_ISFINITE(input.theta) || !PX4_ISFINITE(input.v2)
	    || !PX4_ISFINITE(input.thrust_limit)) {
		result.residual_model_fx = PX4_ISFINITE(input.target(0)) ? input.target(0) : 0.f;
		result.residual_model_fz = PX4_ISFINITE(input.target(1)) ? input.target(1) : 0.f;
		_joint_solution_valid = false;
		return result;
	}

	const float wing_limit = fmaxf(fminf(fabsf(_param_hy_wing_lim_a.get()),
					     fabsf(_param_hy_wing_max_a.get())), 0.f);
	const float thrust_limit = fmaxf(input.thrust_limit, 0.f);
	const float configured_max_thrust = fmaxf(fabsf(_param_hy_max_thrust.get()), 1.f);
	const Vector4f residual_scale = calculate_joint_residual_scale(input);

	Vector4f x = _joint_solution_valid ? _joint_solution : initialize_joint_solution(input, wing_limit);

	if (!x.isAllFinite()) {
		x = initialize_joint_solution(input, wing_limit);
	}

	constrain_joint_solution(x, wing_limit, thrust_limit);

	// 变量尺度把 rad 和 N 转换到近似同量级的无量纲 LM 步长，避免阻尼被变量单位主导。
	Vector4f variable_scale;
	variable_scale(0) = fmaxf(wing_limit, JOINT_MIN_SCALE);
	variable_scale(1) = configured_max_thrust;
	variable_scale(2) = variable_scale(0);
	variable_scale(3) = configured_max_thrust;

	float damping = JOINT_INITIAL_DAMPING;

	for (int iteration = 0; iteration < JOINT_MAX_ITERATIONS; ++iteration) {
		SquareMatrix<float, 4> jacobian_physical;
		const Vector4f residual = calculate_joint_residual(x, input, residual_scale, &jacobian_physical);
		const float cost = residual.norm_squared();

		if (!residual.isAllFinite() || !PX4_ISFINITE(cost) || cost < 1e-10f) {
			break;
		}

		SquareMatrix<float, 4> jacobian_scaled;

		for (int row = 0; row < 4; ++row) {
			for (int column = 0; column < 4; ++column) {
				jacobian_scaled(row, column) = jacobian_physical(row, column) * variable_scale(column);
			}
		}

		SquareMatrix<float, 4> hessian;
		hessian.setZero();
		Vector4f gradient;
		gradient.setZero();

		for (int row = 0; row < 4; ++row) {
			for (int column = 0; column < 4; ++column) {
				for (int residual_index = 0; residual_index < 4; ++residual_index) {
					hessian(row, column) += jacobian_scaled(residual_index, row)
								* jacobian_scaled(residual_index, column);
				}
			}

			for (int residual_index = 0; residual_index < 4; ++residual_index) {
				gradient(row) += jacobian_scaled(residual_index, row) * residual(residual_index);
			}

			hessian(row, row) += damping;
		}

		SquareMatrix<float, 4> hessian_inverse;

		if (!inv(hessian, hessian_inverse)) {
			break;
		}

		const Vector4f normalized_step = -hessian_inverse * gradient;

		if (!normalized_step.isAllFinite() || normalized_step.norm_squared() < 1e-12f) {
			break;
		}

		bool accepted = false;
		bool projected_step_is_small = false;
		float step_scale = 1.f;

		for (int line_search = 0; line_search < JOINT_LINE_SEARCH_STEPS; ++line_search) {
			Vector4f candidate = x;

			for (int variable = 0; variable < 4; ++variable) {
				candidate(variable) += step_scale * normalized_step(variable) * variable_scale(variable);
			}

			constrain_joint_solution(candidate, wing_limit, thrust_limit);

			Vector4f projected_normalized_step;

			for (int variable = 0; variable < 4; ++variable) {
				projected_normalized_step(variable) = (candidate(variable) - x(variable)) / variable_scale(variable);
			}

			if (projected_normalized_step.norm_squared() < 1e-12f) {
				projected_step_is_small = true;
				break;
			}

			const Vector4f candidate_residual = calculate_joint_residual(candidate, input, residual_scale, nullptr);
			const float candidate_cost = candidate_residual.norm_squared();

			if (candidate_residual.isAllFinite() && PX4_ISFINITE(candidate_cost) && candidate_cost < cost) {
				x = candidate;
				damping = math::constrain(damping * 0.5f, 1e-6f, 1e6f);
				accepted = true;
				break;
			}

			step_scale *= 0.5f;
		}

		if (projected_step_is_small) {
			break;
		}

		if (!accepted) {
			damping = math::constrain(damping * 10.f, 1e-6f, 1e6f);
		}
	}

	Vector4f actual_output;
	evaluate_joint_model(x, input, actual_output, nullptr);

	if (x.isAllFinite() && actual_output.isAllFinite()) {
		_joint_solution = x;
		_joint_solution_valid = true;
		result.gamma[0] = x(0);
		result.thrust[0] = x(1);
		result.gamma[1] = x(2);
		result.thrust[1] = x(3);
		result.residual_model_fx = input.target(0) - actual_output(0);
		result.residual_model_fz = input.target(1) - actual_output(1);

	} else {
		_joint_solution_valid = false;
		result.residual_model_fx = input.target(0);
		result.residual_model_fz = input.target(1);
	}

	return result;
}

/**
 * @brief 根据 pitch 力矩目标和尾翼局部速度计算安全的归一化尾翼指令。
 *
 * @usage Run() 的模式0/1公共路径调用；不参与推进器和水翼的二维或四维求解。
 * @param pitch_torque_cmd 期望 pitch 力矩，单位 N*m。
 * @param speed_squared 尾翼模型使用的局部速度平方，单位 (m/s)^2。
 * @param velocity_timestamp hydro_velocity 消息发布时间，单位 us。
 * @param now 当前系统时间，单位 us。
 * @return actuator_servos 使用的归一化尾翼输出，范围 [-1,1]；输入不可用时返回 0。
 */
float HydroAllocator::calculate_tail_servo(float pitch_torque_cmd, float speed_squared,
		hrt_abstime velocity_timestamp, hrt_abstime now)
{
	const float tail_angle_limit = _param_hy_tail_max_a.get();
	const float tail_moment_coefficient = _param_hy_pit_tq2act.get();
	const float minimum_tail_speed = _param_hy_tail_v_min.get();

	const bool velocity_fresh = (velocity_timestamp != 0) && (now >= velocity_timestamp)
				    && ((now - velocity_timestamp) <= VELOCITY_REFRESH_TIMEOUT);
	const bool inputs_valid = PX4_ISFINITE(pitch_torque_cmd) && PX4_ISFINITE(speed_squared)
				  && PX4_ISFINITE(tail_angle_limit) && PX4_ISFINITE(tail_moment_coefficient)
				  && PX4_ISFINITE(minimum_tail_speed);

	if (!velocity_fresh || !inputs_valid || speed_squared < 0.f || tail_angle_limit <= 1e-6f
	    || tail_moment_coefficient <= 1e-6f || minimum_tail_speed < 0.f) {
		return 0.f;
	}

	const float minimum_speed_squared = minimum_tail_speed * minimum_tail_speed;

	if (speed_squared < minimum_speed_squared) {
		// 低速时尾翼没有足够水动力权限；将 Hydro 增量置零，避免把不可实现的 M_cmd 转换成持续满舵。
		// 注意：control_allocator 后续仍可能叠加 CA_SV_CS2_TRIM，因此这里的 0 不等于最终舵机物理中位。
		return 0.f;
	}

	float tail_authority_blend = 1.f;

	if (minimum_tail_speed > 1e-3f) {
		// 从 V_min 到 2*V_min 使用 smoothstep 平滑恢复尾翼权限，避免越过门槛时 Hydro 增量从 0 瞬间跳到大舵量。
		const float tail_speed = sqrtf(speed_squared);
		const float transition_progress = math::constrain((tail_speed - minimum_tail_speed) / minimum_tail_speed,
						  0.f, 1.f);
		tail_authority_blend = transition_progress * transition_progress * (3.f - 2.f * transition_progress);
	}

	// 模型：M_tail = -K_tail * V_tail^2 * delta_tail。
	// 乘以最大物理舵角后得到归一化满量程对应的最大 pitch 力矩。
	const float full_scale_pitch_torque = tail_moment_coefficient * speed_squared * tail_angle_limit;

	if (!PX4_ISFINITE(full_scale_pitch_torque) || full_scale_pitch_torque <= 1e-6f) {
		return 0.f;
	}

	return tail_authority_blend * math::constrain(-pitch_torque_cmd / full_scale_pitch_torque, -1.f, 1.f);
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
	// 作用：HY_ALLOCATE_MODE=2时直接生成执行器输出；模式0/1时油门杆切换推进器启停，HY_THR_MAX限制启动后的最大油门。
	_manual_control_setpoint_sub.copy(&_manual_control_setpoint);

	// 话题：vehicle_status
	// 来源：commander。
	// 作用：只有 STAB 和 MANUAL 允许分配器产生非零输出，其它导航模式立即清零执行器。
	_vehicle_status_sub.update(&_vehicle_status);

	// 只有自稳和手动导航模式允许产生非零执行器输出。
	const bool navigation_output_allowed = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB)
					       || (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL);
	const bool armed = (_vehicle_status.arming_state ==
			    vehicle_status_s::ARMING_STATE_ARMED); ///< 只有解锁后才允许发布非零电机命令。
	///< 0 现有分配，1 四维联合，2 遥控器直通。
	const int32_t allocate_mode_value = _param_hy_allocate_mode.get();
	///< 非法参数值按禁止输出处理。
	const bool allocate_mode_valid = (allocate_mode_value == static_cast<int32_t>(AllocationMode::Legacy))
					 || (allocate_mode_value == static_cast<int32_t>(AllocationMode::Joint))
					 || (allocate_mode_value == static_cast<int32_t>(AllocationMode::Manual));

	const hrt_abstime now = hrt_absolute_time();
	hydro_fold_setpoint_s hydro_fold_msg{}; // 独立于8路torque；默认inactive使PF8/PF9停止输出。
	hydro_fold_msg.timestamp = now;
	const float configured_thr_max = _param_hy_thr_max.get();
	// 参数异常时回退到不降额的 1.0，避免损坏的参数值意外关闭推进器。
	const float thr_max = PX4_ISFINITE(configured_thr_max) ?
			      math::constrain(configured_thr_max, 0.f, 1.f) : 1.f; ///< 单推进器允许的最大归一化油门。

	if (!navigation_output_allowed || !allocate_mode_valid) {
		_legacy_solution_valid = false;
		_joint_solution_valid = false;
		// 禁止输出期间物理折叠舵机收到0指令；同步复位内部状态，避免重新进入模式2时跳变。
		_manual_wing_fold_output = 0.f;
		_manual_hydrofoil_fold_output = 0.f;
		actuator_motors_s hydro_motors_msg{0};
		actuator_servos_s hydro_servos_msg{0};

		// 消息已零初始化；只更新时间戳即可保证所有通道输出为 0，且不会因错误通道参数发生数组越界。
		hydro_motors_msg.timestamp = now;
		hydro_motors_msg.timestamp_sample = now;
		hydro_servos_msg.timestamp = now;
		hydro_servos_msg.timestamp_sample = now;

		_hydro_motors_pub.publish(hydro_motors_msg);
		_hydro_servos_pub.publish(hydro_servos_msg);
		_hydro_fold_pub.publish(hydro_fold_msg);

		ScheduleDelayed(100_ms);
		perf_end(_loop_perf);
		return;
	}

	const AllocationMode allocate_mode = static_cast<AllocationMode>(allocate_mode_value);

	if (allocate_mode == AllocationMode::Manual) {
		// HY_ALLOCATE_MODE=2 时，无论当前是 STAB 还是 MANUAL，均绕过物理控制分配和电机控制。
		_legacy_solution_valid = false;
		_joint_solution_valid = false;
		actuator_motors_s hydro_motors_msg{0};
		actuator_servos_s hydro_servos_msg{0};
		hydro_motors_msg.timestamp = now;
		hydro_motors_msg.timestamp_sample = _manual_control_setpoint.timestamp;
		hydro_servos_msg.timestamp = now;
		hydro_servos_msg.timestamp_sample = _manual_control_setpoint.timestamp;

		// 消息零初始化并每周期发布，确保切入模式2后所有电机立即归零，不保留上一次自动分配输出。
		_hydro_motors_pub.publish(hydro_motors_msg);

		const bool manual_input_valid =
			_manual_control_setpoint.valid; ///< RC 数据整体有效标志；无效时折叠输出停用，其余映射通道归零。
		const float torque1_command = manual_torque_command(manual_input_valid, _manual_control_setpoint.roll);
		const float torque2_command = manual_torque_command(manual_input_valid, _manual_control_setpoint.pitch);
		const float torque4_command = manual_torque_command(manual_input_valid, _manual_control_setpoint.yaw);
		const float torque5_command = manual_torque_command(manual_input_valid, _manual_control_setpoint.throttle);
		const float torque6_command = manual_torque_command(manual_input_valid, _manual_control_setpoint.aux1);
		const float torque7_command = manual_torque_command(manual_input_valid, _manual_control_setpoint.aux2);
		const float wing_fold_target = manual_three_position_target(manual_input_valid,
					       _manual_control_setpoint.aux3);
		const float hydrofoil_fold_target = manual_three_position_target(manual_input_valid,
						    _manual_control_setpoint.aux4);

		// aux3/aux4 的 -1、0、1 选择三个定点；MIN/MAX为1000/2000us时0对应1500us，中途由可调增量限制。
		_manual_wing_fold_output = advance_fold_servo_command(_manual_wing_fold_output, wing_fold_target,
					   _param_hy_wing_fld_spd.get());
		_manual_hydrofoil_fold_output = advance_fold_servo_command(_manual_hydrofoil_fold_output,
						 hydrofoil_fold_target, _param_hy_foil_fld_spd.get());

		// 模式2的Servo3/8暂不分配：NaN使输出框架采用disarmed值，不能误把0位当成折叠中位。
		hydro_servos_msg.control[2] = NAN; // torque3保留给未来用途，当前不驱动目标舵机。
		hydro_servos_msg.control[7] = NAN; // torque8保留给未来用途，当前不驱动目标舵机。
		set_servo_output(hydro_servos_msg, MANUAL_TORQUE1_OUTPUT_INDEX, torque1_command);
		set_servo_output(hydro_servos_msg, MANUAL_TORQUE2_OUTPUT_INDEX, torque2_command);
		set_servo_output(hydro_servos_msg, MANUAL_TORQUE4_OUTPUT_INDEX, torque4_command);
		set_servo_output(hydro_servos_msg, MANUAL_TORQUE5_OUTPUT_INDEX, torque5_command);
		set_servo_output(hydro_servos_msg, MANUAL_TORQUE6_OUTPUT_INDEX, torque6_command);
		set_servo_output(hydro_servos_msg, MANUAL_TORQUE7_OUTPUT_INDEX, torque7_command);

		_hydro_servos_pub.publish(hydro_servos_msg);
		// 仅在手动输入有效时允许PF8/PF9接收折叠位置；0为中位，速度仍由HY_*_FLD_SPD限幅。
		hydro_fold_msg.active = manual_input_valid;
		hydro_fold_msg.wing_fold = _manual_wing_fold_output;
		hydro_fold_msg.hydrofoil_fold = _manual_hydrofoil_fold_output;
		_hydro_fold_pub.publish(hydro_fold_msg);

		ScheduleDelayed(100_ms);
		perf_end(_loop_perf);
		return;
	}

	// 模式0/1关闭PF8/PF9折叠输出；复位状态，下次进入模式2从0位平滑起步。
	_manual_wing_fold_output = 0.f;
	_manual_hydrofoil_fold_output = 0.f;
	_hydro_fold_pub.publish(hydro_fold_msg);

	// 话题：vehicle_attitude
	// 来源：估计器姿态输出。
	// 作用：HY_ALLOCATE_MODE=0/1时使用当前俯仰角，将机体系期望力旋转到水翼分配所需坐标系。
	_vehicle_attitude_sub.copy(&_vehicle_attitude);
	Eulerf euler_angles(Quatf(_vehicle_attitude.q));
	const float theta = euler_angles.theta();

	// 这里假设hydro_thrust_setpoint / hydro_torque_setpoint已经是物理量，单位分别为N和N*m。
	const float Fx_cmd = _hydro_thrust_setpoint_msg.xyz[0];
	const float Fz_cmd = _hydro_thrust_setpoint_msg.xyz[2];
	const float L_cmd = _hydro_torque_setpoint_msg.xyz[0];
	const float M_cmd = _hydro_torque_setpoint_msg.xyz[1];
	const float N_cmd = _hydro_torque_setpoint_msg.xyz[2];

	// 话题：hydro_velocity
	// 来源：hydro_pos_control。
	// 作用：speed_squared携带V^2，用于水翼力计算。
	_hydro_velocity_sub.update(&_hydro_velocity_msg);
	const float v2 = _hydro_velocity_msg.speed_squared;

	///< 单个推进器最大推力，单位 N；两台总纵向上限为其2倍。
	const float max_thrust = _param_hy_max_thrust.get();
	const bool motor_output_enabled = armed && hydro_control::is_motor_output_enabled(
			_manual_control_setpoint.valid, _manual_control_setpoint.throttle);
	const float thrust_limit = motor_output_enabled && PX4_ISFINITE(max_thrust) && max_thrust > 0.f ?
				   thr_max * max_thrust : 0.f; ///< 电机关闭时约束 T=0，启动后按参数限制单推进器物理推力。
	// 电机关闭时仍运行控制分配，左右主水翼和尾翼继续按当前目标与水动力模型求解。
	const float tail_servo = calculate_tail_servo(M_cmd, v2, _hydro_velocity_msg.timestamp, now);

	AutomaticAllocationInput allocation_input;
	allocation_input.target(0) = Fx_cmd * cosf(theta) - Fz_cmd * sinf(theta);
	allocation_input.target(1) = Fx_cmd * sinf(theta) + Fz_cmd * cosf(theta);
	allocation_input.target(2) = L_cmd;
	allocation_input.target(3) = N_cmd;
	allocation_input.theta = theta;
	allocation_input.v2 = v2;
	allocation_input.thrust_limit = thrust_limit;

	AutomaticAllocationResult allocation_result;

	if (allocate_mode == AllocationMode::Legacy) {
		// 模式0只进入原有分配函数；四维联合求解的状态和策略不会混入该路径。
		_joint_solution_valid = false;
		allocation_result = allocate_legacy(allocation_input);

	} else {
		// 模式1只进入四维联合有约束求解函数。
		_legacy_solution_valid = false;
		allocation_result = allocate_joint(allocation_input);
	}

	// 两种自动分配方法都返回模型坐标 command-actual 残差；在公共出口旋转回上游 Fx/Fz 坐标系。
	const float residual_fx = allocation_result.residual_model_fx * cosf(theta)
				  + allocation_result.residual_model_fz * sinf(theta);
	const float residual_fz = -allocation_result.residual_model_fx * sinf(theta)
				  + allocation_result.residual_model_fz * cosf(theta);

	hydro_allocation_residual_s hydro_allocation_residual_msg{0};

	hydro_allocation_residual_msg.residual_fx = residual_fx;
	hydro_allocation_residual_msg.residual_fz = residual_fz;
	// 将产生本条残差的原始目标放在同一消息中，上游才能在控制器/分配器不同频率下重建配对实际力。
	hydro_allocation_residual_msg.command_fx = Fx_cmd;
	hydro_allocation_residual_msg.command_fz = Fz_cmd;

	// ---------------- 执行器输出：归一化并限幅 ----------------
	const float wing_max_rad = _param_hy_wing_max_a.get();
	const float left_servo = (wing_max_rad > 1e-6f) ?
				 math::constrain(allocation_result.gamma[0] / wing_max_rad, -1.f, 1.f) : 0.f;
	const float right_servo = (wing_max_rad > 1e-6f) ?
				  math::constrain(allocation_result.gamma[1] / wing_max_rad, -1.f, 1.f) : 0.f;
	const float left_motor = motor_output_enabled && (max_thrust > 1e-6f) ?
				 math::constrain(allocation_result.thrust[0] / max_thrust, 0.f, thr_max) : 0.f;
	const float right_motor = motor_output_enabled && (max_thrust > 1e-6f) ?
				  math::constrain(allocation_result.thrust[1] / max_thrust, 0.f, thr_max) : 0.f;

	actuator_motors_s hydro_motors_msg{0};
	actuator_servos_s hydro_servos_msg{0};

	hydro_motors_msg.timestamp = now;
	hydro_motors_msg.timestamp_sample = _hydro_thrust_setpoint_msg.timestamp_sample;
	hydro_servos_msg.timestamp = now;
	hydro_servos_msg.timestamp_sample = _hydro_torque_setpoint_msg.timestamp_sample;

	// HY_ALLOCATE_MODE=0/1 时，STAB 和 MANUAL 都发布对应自动分配方法的结果。
	set_motor_output(hydro_motors_msg, _params.hy_rt_idx[0], left_motor);
	set_motor_output(hydro_motors_msg, _params.hy_rt_idx[1], right_motor);
	set_servo_output(hydro_servos_msg, _params.hy_sv_idx[0], left_servo);
	set_servo_output(hydro_servos_msg, _params.hy_sv_idx[1], right_servo);
	set_servo_output(hydro_servos_msg, _params.hy_sv_idx[2], math::constrain(tail_servo, -1.f, 1.f));

	// 话题：hydro_motors
	// 来源：本控制分配器。
	// 作用：向执行器输出链路发送归一化后的左右水下推进器指令。
	_hydro_motors_pub.publish(hydro_motors_msg);

	// 话题：hydro_servos
	// 来源：本控制分配器。
	// 作用：向执行器输出链路发送归一化后的左右水翼和尾翼舵机指令。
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
