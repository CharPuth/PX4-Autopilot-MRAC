/****************************************************************************
 *
 *   Copyright (c) 2013-2023 PX4 Development Team. All rights reserved.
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

#include "HydroPositionControl.hpp"

#include <px4_platform_common/events.h>

#include <lib/mathlib/mathlib.h>

using math::radians;

/**
 * @brief 构造 hydro_pos_control 模块实例。
 *
 * @param 无显式参数；通过 PX4 ModuleParams 和 WorkItem 基类完成参数和工作队列初始化。
 *
 * @usage 仅由 `task_spawn()` 创建模块对象时调用；工作队列使用 nav_and_controllers。
 */
HydroPositionControl::HydroPositionControl() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME ": cycle"))
{
}

/**
 * @brief 析构 hydro_pos_control 模块实例。
 *
 * @param 无。
 *
 * @usage 模块退出或初始化失败清理时调用，负责释放性能计数器。
 */
HydroPositionControl::~HydroPositionControl()
{
	perf_free(_loop_perf);
}

/**
 * @brief 初始化模块订阅和调度触发源。
 *
 * @param 无。
 * @return true 表示 manual_control_setpoint 回调注册成功；false 表示模块不能启动。
 *
 * @usage `task_spawn()` 创建对象后立即调用；成功后由遥控器输入更新触发 Run()。
 */
bool HydroPositionControl::init()
{
	// 通过订阅回调保持模块被调度运行
	if (!_manual_control_setpoint_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

/**
 * @brief 对有限输入做限幅，对 NaN/Inf 输入返回 0。
 *
 * @param v 待限幅的输入值。
 * @param min_v 输出下限。
 * @param max_v 输出上限。
 * @return 若 `v` 有限则返回限幅后的值，否则返回 0。
 *
 * @usage 将遥控器输入映射为 roll/pitch 期望角时使用，避免非法值发布出去。
 */
static float constrain_finite(float v, float min_v, float max_v)
{
	if (!PX4_ISFINITE(v)) {
		return 0.f;
	}

	return math::constrain(v, min_v, max_v);
}

/**
 * @brief 从 PX4 参数系统读取并缓存 hydro_pos_control 所需参数。
 *
 * @param 无；参数通过 DEFINE_PARAMETERS 生成的成员对象读取。
 *
 * @usage 参数更新消息到来或首次运行缓存未初始化时调用。MRAC 参数、限幅、速度估计参数都在这里同步。
 */
void HydroPositionControl::_update_cached_params_from_param_system()
{
	// 从 PX4 参数系统读取参数，并缓存到本模块成员变量。
	//
	// 目的：
	// - Run() 内部不直接堆叠大量 param.get()，保证主控制逻辑更清晰；
	// - MRAC 算法库不直接读参数：由模块层负责读取、缓存、并在调用 update() 时传入与限幅。
	//
	// 注意：这里更新的是“缓存”，并不做行为控制；控制逻辑仍在 Run() 里统一发布期望力和期望角度。
	_mav_params.m = _param_hy_mass.get();
	_mav_params.G_bar = _param_hy_g_bar.get();
	_mav_params.T_max = _param_hy_t_max.get();

	_depth_adp_params.omega = _param_hy_d_omega.get();
	_depth_adp_params.zeta = _param_hy_d_zeta.get();
	_depth_adp_params.h_Lambda_min = _param_hy_d_lmin.get();
	_depth_adp_params.h_Lambda_max = 10.0f;
	_depth_adp_params.h_Theta_max = _param_hy_d_tmax.get();
	_depth_adp_params.h_Lambda_dot_max = 1.0f;
	_depth_adp_params.h_Theta_dot_max = 1.0f;
	_depth_adp_params.h_err_deadzone = 0.01f;
	_depth_adp_params.h_residual_deadzone = 0.0f;
	_depth_adp_params.h_residual_max = 20.0f;
	_depth_adp_params.h_PCH_gain = 1.0f;
	_depth_adp_params.h_pch_error_deadzone = 0.02f;
	_depth_adp_params.h_large_residual_threshold = 5.0f;
	_depth_adp_params.h_adaptive_enable = 1.0f;
	_depth_adp_params.h_reset_on_ref_change = 0.0f;
	_depth_adp_params.freeze_adaptation_on_large_residual = 1.0f;
	_depth_adp_params.Gamma_diag(0) = _param_hy_d_g0.get();
	_depth_adp_params.Gamma_diag(1) = _param_hy_d_g1.get();
	_depth_adp_params.Gamma_diag(2) = _param_hy_d_g2.get();
	_depth_adp_params.Gamma_diag(3) = _param_hy_d_g3.get();
	_depth_adp_params.Gamma_diag(4) = _param_hy_d_g4.get();
	_depth_adp_params.Gamma_diag(5) = _param_hy_d_g5.get();

	_speed_adp_params.lambda = _param_hy_v_lambda.get();
	_speed_adp_params.v_Lambda_min = _param_hy_v_lmin.get();
	_speed_adp_params.v_Lambda_max = 10.0f;
	_speed_adp_params.v_Theta_max = _param_hy_v_tmax.get();
	_speed_adp_params.v_Lambda_dot_max = 1.0f;
	_speed_adp_params.v_Theta_dot_max = 1.0f;
	_speed_adp_params.v_err_deadzone = 0.01f;
	_speed_adp_params.v_residual_deadzone = 0.0f;
	_speed_adp_params.v_residual_max = 20.0f;
	_speed_adp_params.v_PCH_gain = 1.0f;
	_speed_adp_params.v_pch_error_deadzone = 0.02f;
	_speed_adp_params.v_large_residual_threshold = 5.0f;
	_speed_adp_params.v_adaptive_enable = 1.0f;
	_speed_adp_params.v_reset_on_ref_change = 0.0f;
	_speed_adp_params.freeze_adaptation_on_large_residual = 1.0f;
	_speed_adp_params.Gamma_diag(0) = _param_hy_v_g0.get();
	_speed_adp_params.Gamma_diag(1) = _param_hy_v_g1.get();
	_speed_adp_params.Gamma_diag(2) = _param_hy_v_g2.get();
	_speed_adp_params.Gamma_diag(3) = _param_hy_v_g3.get();
	_speed_adp_params.Gamma_diag(4) = _param_hy_v_g4.get();
	_speed_adp_params.Gamma_diag(5) = _param_hy_v_g5.get();

	_fz_min = _param_hy_fz_min.get();
	_fz_max = _param_hy_fz_max.get();
	_fx_min = _param_hy_fx_min.get();
	_fx_max = _param_hy_fx_max.get();
	_pos_jump_gate = math::max(_param_hy_pos_jmp_gate.get(), 0.01f);
	_velocity_calc_params.method = (_param_hy_vel_method.get() == 1) ? VelocityCalc::Method::Kalman :
				       VelocityCalc::Method::SlidingWindow; // QGC 速度算法选择：0=滑窗，1=Kalman
	_velocity_calc_params.sliding_window = static_cast<uint8_t>(math::constrain(_param_hy_vel_win.get(), int32_t{2},
					       int32_t{100})); // 滑窗样本数，限制在 VelocityCalc 支持范围
	_velocity_calc_params.outlier_min_gate = _pos_jump_gate; // 滑窗跳点剔除最小门限，单位 m
	_velocity_calc_params.kalman.sigma_acc = _param_hy_kf_sig_acc.get(); // Kalman 加速度噪声，单位 m/s^2
	_velocity_calc_params.kalman.sigma_acc_bias_rw = _param_hy_kf_sig_bias.get(); // Kalman 加速度零偏随机游走
	_velocity_calc_params.kalman.sigma_lever_rw =
		_param_hy_kf_sig_lev.get(); // Kalman 杆臂随机游走，单位 m/sqrt(s)
	_velocity_calc_params.kalman.sigma_mocap_pos = _param_hy_kf_sig_pos.get(); // Kalman 位置测量噪声，单位 m
	_velocity_calc_params.kalman.init_vel_std = _param_hy_kf_init_v.get(); // Kalman 初始速度标准差，单位 m/s
	_velocity_calc_params.kalman.init_bias_std = _param_hy_kf_init_b.get(); // Kalman 初始加速度零偏标准差
	_velocity_calc_params.kalman.init_lever_std = _param_hy_kf_init_l.get(); // Kalman 初始杆臂标准差，单位 m
	_velocity_calc_params.kalman.max_predict_dt = _param_hy_kf_max_dt.get(); // Kalman 单步预测最大 dt，单位 s
	_velocity_calc_params.kalman.mocap_gate_chi2 = _param_hy_kf_gate.get(); // Kalman 位置创新卡方门限
	_velocity_calc_params.kalman.gravity = matrix::Vector3f(0.f, 0.f, _param_hy_kf_grav_z.get()); // 世界系重力向量
	_velocity_calc_params.kalman.lever_arm_RI_R = matrix::Vector3f(_param_hy_kf_lev_x.get(), _param_hy_kf_lev_y.get(),
			_param_hy_kf_lev_z.get()); // r_RI_R：从动捕刚体原点 R 指向 IMU 原点 I，表达在 R 系，单位 m

	// 遥控杆到期望姿态角的映射幅值，参数单位为 deg，内部使用 rad。
	_manual_pitch_max = radians(_param_hy_pos_p_max.get());
	_manual_roll_max = radians(_param_hy_pos_r_max.get());

	// residual model + residual estimator tuning defaults
	_mav_residual_model_params.rho = 1000.f;
	_mav_residual_model_params.wing_kl = 5.f;
	_mav_residual_model_params.rt_max_thrust = 30.f;
	_mav_residual_model_params.th_max_gain = 2.f;
	_mav_residual_model_params.x1 = 0.0f;
	_mav_residual_model_params.z1 = 0.0f;

	_allocation_residual_params.residual_deadzone_fx = 0.0f;
	_allocation_residual_params.residual_deadzone_fz = 0.0f;
	_allocation_residual_params.residual_max_fx = 20.0f;
	_allocation_residual_params.residual_max_fz = 20.0f;
	_allocation_residual_params.residual_filter_tau = 0.0f;
	_allocation_residual_params.residual_filter_enable = false;
	_allocation_residual_params.pch_gain_fx = 1.0f;
	_allocation_residual_params.pch_gain_fz = 1.0f;
	_allocation_residual_params.residual_feedback_enable = true;
}

/**
 * @brief 确保参数缓存至少初始化过一次。
 *
 * @param 无。
 *
 * @usage Run() 每次循环都会调用；如果上电后还没有收到 parameter_update，该函数会主动加载一次参数。
 */
void HydroPositionControl::_ensure_cached_params_initialized()
{
	// 上电后如果没有触发 parameter_update，这些缓存可能仍是默认值。
	// 这里用一个简单的判据（m 未初始化/不合理）来做一次兜底初始化。
	if (PX4_ISFINITE(_mav_params.m) && (_mav_params.m > 0.f)) {
		return;
	}

	_update_cached_params_from_param_system();

	// 额外保证 m 为合理值，避免 MRAC 内部出现除零/发散
	_mav_params.m = math::max(_mav_params.m, 0.1f);
}

/**
 * @brief 重置深度/速度自适应控制器内部状态。
 *
 * @param 无。
 *
 * @usage 每次进入自稳模式时调用；MRAC 会在下一次 update() 根据当前测量重新初始化自适应参数。
 */
void HydroPositionControl::_reset_adaptive_controllers()
{
	_depth_mrac = DepthMRAC{};
	_speed_mrac = SpeedMRAC{};
	_allocation_residual = AllocationResidual{};

	_last_fx_sp = 0.f;
	_last_fz_sp = 0.f;
	_delta_fx_pch = 0.f;
	_delta_fz_pch = 0.f;
}

/**
 * @brief hydro_pos_control 主循环。
 *
 * @param 无；由 PX4 WorkQueue 在 manual_control_setpoint 更新回调中调度。
 *
 * @usage 该函数完成传感器/参数更新、动捕位置到速度估计，以及期望角度/期望力输出发布。
 */
void HydroPositionControl::Run()
{
	if (should_exit()) {   // 检查是否要退出。如果系统要求这个模块停止工作，
		_manual_control_setpoint_sub.unregisterCallback(); // 就把回调取消，
		exit_and_cleanup();                   // 然后收尾退出。
		return;
	}

	perf_begin(_loop_perf);   // 开始给这次循环计时。

	if (!_manual_control_setpoint_sub.update(&_manual_control_setpoint)) {
		perf_end(_loop_perf);
		return;
	}

	// 本次控制循环时间戳（us）。用于 uORB 消息的 timestamp/timestamp_sample。
	const hrt_abstime now = hrt_absolute_time();

	_vehicle_status_sub.update(&_vehicle_status);
	const bool in_stab = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB);

	if (!in_stab) {
		_last_fx_sp = 0.0f;
		_last_fz_sp = 0.0f;
	}

	// 参数更新
	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update{};
		_parameter_update_sub.copy(&param_update);
		updateParams();
		_update_cached_params_from_param_system();
	}

	_ensure_cached_params_initialized();

	// 速度和深度控制器仍然只在 vehicle_mocap_odometry 更新时运行。
	if (_mocap_odometry_sub.update(&_mocap_odometry)) {
		if (in_stab && !_was_in_stab) {
			_reset_adaptive_controllers();
		}

		// dt (s)
		float dt = 0.f;
		static constexpr float DT_MIN = 0.01f;
		static constexpr float DT_MAX = 0.05f;

		// 优先使用动捕里程计的采样时间戳计算控制周期。
		const hrt_abstime ts = (_mocap_odometry.timestamp_sample != 0) ? _mocap_odometry.timestamp_sample :
				       ((_mocap_odometry.timestamp != 0) ? _mocap_odometry.timestamp : now); // 动捕采样时间戳，单位 us

		if ((_last_ctrl_ts != 0) && (ts > _last_ctrl_ts)) {
			dt = math::constrain((ts - _last_ctrl_ts) * 1e-6f, DT_MIN, DT_MAX);
			_last_ctrl_ts = ts;

		} else {
			dt = math::constrain((now - _last_ctrl_ts) * 1e-6f, DT_MIN, DT_MAX);
			_last_ctrl_ts = now;
		}


		// =====================
		// 动捕位置 -> 微分速度：u,w (body FRD) 与 hdot
		// =====================
		_vehicle_attitude_sub.update(&_vehicle_attitude);
		_vehicle_acceleration_sub.update(&_vehicle_acceleration);
		_vehicle_angular_velocity_sub.update(&_vehicle_angular_velocity);

		const bool mocap_position_valid = PX4_ISFINITE(_mocap_odometry.position[0]) // 动捕三轴位置是否都有效
						  && PX4_ISFINITE(_mocap_odometry.position[1])
						  && PX4_ISFINITE(_mocap_odometry.position[2]);
		const bool acceleration_valid = PX4_ISFINITE(_vehicle_acceleration.xyz[0]) // Kalman IMU 预测输入是否有效
						&& PX4_ISFINITE(_vehicle_acceleration.xyz[1])
						&& PX4_ISFINITE(_vehicle_acceleration.xyz[2]);
		const bool attitude_valid = PX4_ISFINITE(_vehicle_attitude.q[0]) // 姿态四元数是否有效且不是全零
					    && PX4_ISFINITE(_vehicle_attitude.q[1])
					    && PX4_ISFINITE(_vehicle_attitude.q[2])
					    && PX4_ISFINITE(_vehicle_attitude.q[3])
					    && (fabsf(_vehicle_attitude.q[0]) + fabsf(_vehicle_attitude.q[1])
						+ fabsf(_vehicle_attitude.q[2]) + fabsf(_vehicle_attitude.q[3]) > 0.5f);
		_q = PX4_ISFINITE(_vehicle_angular_velocity.xyz[1]) ? _vehicle_angular_velocity.xyz[1] : NAN;

		if (mocap_position_valid) {
			_h = _mocap_odometry.position[2];

			const matrix::Vector3f mocap_position(_mocap_odometry.position[0], _mocap_odometry.position[1],
							      _mocap_odometry.position[2]); // 世界系位置测量，单位 m
			const matrix::Vector3f accel_body(_vehicle_acceleration.xyz[0], _vehicle_acceleration.xyz[1],
							  _vehicle_acceleration.xyz[2]); // body FRD 加速度测量，单位 m/s^2，包含重力
			const matrix::Quatf q_nb(_vehicle_attitude.q); // body 到世界系的姿态四元数
			VelocityCalc::Params sliding_params =
				_velocity_calc_params; // 滑窗算法调试实例参数，保留 QGC 滑窗长度/跳点门限
			sliding_params.method = VelocityCalc::Method::SlidingWindow;
			VelocityCalc::Params kalman_params =
				_velocity_calc_params; // Kalman 算法调试实例参数，保留 QGC Kalman 噪声/门限
			kalman_params.method = VelocityCalc::Method::Kalman;

			const bool sliding_ready = _velocity_calc_sliding.update(mocap_position, ts,
						   sliding_params); // 滑窗速度是否有效
			const bool kalman_ready = attitude_valid && acceleration_valid
						  && _velocity_calc_kalman.update(mocap_position, ts, accel_body, q_nb, kalman_params); // Kalman速度是否有效

			const matrix::Vector3f sliding_world = sliding_ready ? _velocity_calc_sliding.velocity() :
							       matrix::Vector3f(NAN, NAN, NAN); // 滑窗世界系速度，单位 m/s
			const matrix::Vector3f kalman_world = kalman_ready ? _velocity_calc_kalman.velocity() :
							      matrix::Vector3f(NAN, NAN, NAN); // Kalman世界系速度，单位 m/s
			matrix::Vector3f sliding_body(NAN, NAN, NAN); // 滑窗 body FRD 速度，单位 m/s
			matrix::Vector3f kalman_body(NAN, NAN, NAN);  // Kalman body FRD 速度，单位 m/s

			if (attitude_valid) {
				const matrix::Dcmf R_nb{matrix::Quatf(_vehicle_attitude.q)}; // body 到世界系旋转矩阵

				if (sliding_ready) {
					sliding_body = R_nb.transpose() * sliding_world;
				}

				if (kalman_ready) {
					kalman_body = R_nb.transpose() * kalman_world;
				}
			}

			static constexpr hrt_abstime VELOCITY_DEBUG_ARRAY_INTERVAL_US{50000}; // debug_array发布间隔，20Hz

			if ((_last_velocity_debug_pub == 0) || (now - _last_velocity_debug_pub >= VELOCITY_DEBUG_ARRAY_INTERVAL_US)) {
				_last_velocity_debug_pub = now;
				debug_array_s velocity_debug_msg{};
				velocity_debug_msg.timestamp = now;
				velocity_debug_msg.id = 1;
				velocity_debug_msg.name[0] = 'v';
				velocity_debug_msg.name[1] = 'e';
				velocity_debug_msg.name[2] = 'l';
				velocity_debug_msg.name[3] = '_';
				velocity_debug_msg.name[4] = 'c';
				velocity_debug_msg.name[5] = 'm';
				velocity_debug_msg.name[6] = 'p';

				for (uint8_t i = 0; i < debug_array_s::ARRAY_SIZE; i++) {
					velocity_debug_msg.data[i] = NAN;
				}

				// data[0..2]   : 滑窗世界系速度 vx/vy/vz, m/s
				// data[3..5]   : Kalman世界系速度 vx/vy/vz, m/s
				// data[6..8]   : Kalman - 滑窗 的世界系速度差, m/s
				// data[9..11]  : 滑窗 body FRD 速度 u/v/w, m/s
				// data[12..14] : Kalman body FRD 速度 u/v/w, m/s
				// data[15..17] : Kalman - 滑窗 的 body FRD 速度差, m/s
				// data[18]     : 滑窗 ready 标志，1=有效，0=无效
				// data[19]     : Kalman ready 标志，1=有效，0=无效
				// data[20]     : 当前控制选择，0=滑窗，1=Kalman
				for (uint8_t axis = 0; axis < 3; axis++) {
					velocity_debug_msg.data[axis] = sliding_world(axis);
					velocity_debug_msg.data[axis + 3] = kalman_world(axis);
					velocity_debug_msg.data[axis + 6] = kalman_world(axis) - sliding_world(axis);
					velocity_debug_msg.data[axis + 9] = sliding_body(axis);
					velocity_debug_msg.data[axis + 12] = kalman_body(axis);
					velocity_debug_msg.data[axis + 15] = kalman_body(axis) - sliding_body(axis);
				}

				velocity_debug_msg.data[18] = sliding_ready ? 1.f : 0.f;
				velocity_debug_msg.data[19] = kalman_ready ? 1.f : 0.f;
				velocity_debug_msg.data[20] = (_velocity_calc_params.method == VelocityCalc::Method::Kalman) ? 1.f : 0.f;
				_velocity_debug_array_pub.publish(velocity_debug_msg);
			}

			const bool use_kalman_velocity = (_velocity_calc_params.method ==
							  VelocityCalc::Method::Kalman); // 控制通道选择哪套速度
			const bool velocity_ready = use_kalman_velocity ? kalman_ready : sliding_ready; // 被选中算法的速度是否有效

			if (velocity_ready && attitude_valid) {
				const matrix::Vector3f v_ned = use_kalman_velocity ? kalman_world :
							       sliding_world; // 被控制器使用的世界系速度
				const matrix::Vector3f v_body = use_kalman_velocity ? kalman_body : sliding_body; // 被控制器使用的body速度

				_u = v_body(0);
				_w = v_body(2);
				_hdot = v_ned(2);

			} else {
				_u = NAN;
				_w = NAN;
				_hdot = NAN;
			}

		} else {
			_u = NAN;
			_w = NAN;
			_h = NAN;
			_hdot = NAN;
			_q = NAN;
		}

		// =====================
		// 发布期望力
		// =====================
		_hydro_allocate_message_sub.update(&_hydro_allocate_message);

		float fx_sp = 0.0f;
		float fz_sp = 0.0f;

		const bool control_state_valid = PX4_ISFINITE(_h) && PX4_ISFINITE(_hdot) && PX4_ISFINITE(_u)
						 && PX4_ISFINITE(_w) && PX4_ISFINITE(_q)
						 && PX4_ISFINITE(_vehicle_attitude.q[0]) && PX4_ISFINITE(_vehicle_attitude.q[1])
						 && PX4_ISFINITE(_vehicle_attitude.q[2]) && PX4_ISFINITE(_vehicle_attitude.q[3]);

		if (in_stab && control_state_valid) {
			const float theta = matrix::Eulerf(matrix::Quatf(_vehicle_attitude.q)).theta();
			float residual_fx = 0.0f;
			float residual_fz = 0.0f;

			const bool have_residual_input = (_hydro_allocate_message.timestamp > 0u) &&
							 PX4_ISFINITE(_hydro_allocate_message.actuator_optimed[0]) &&
							 PX4_ISFINITE(_hydro_allocate_message.actuator_optimed[1]) &&
							 PX4_ISFINITE(_hydro_allocate_message.actuator_optimed[2]) &&
							 PX4_ISFINITE(_hydro_allocate_message.actuator_optimed[3]);

			if (have_residual_input) {
				const float T1 = _hydro_allocate_message.actuator_optimed[2];
				const float T2 = _hydro_allocate_message.actuator_optimed[3];
				const float dw1 = _hydro_allocate_message.actuator_optimed[0];
				const float dw2 = _hydro_allocate_message.actuator_optimed[1];

				const auto residual = _allocation_residual.update(T1, T2, dw1, dw2, _last_fx_sp, _last_fz_sp,
						      _u, _w, _q, theta, dt, _mav_residual_model_params,
						      _allocation_residual_params);
				residual_fx = residual.treated_delta_fx;
				residual_fz = residual.treated_delta_fz;
			}

			_delta_fx_pch = residual_fx;
			_delta_fz_pch = residual_fz;

			const float depth = _h;
			const float depth_sp = _param_hy_depth_sp.get();

			const float nu_h = _hdot; // 与 depth 同向（向下为正）
			const float Fb_z = _depth_mrac.compute_baseline(depth, nu_h, depth_sp, _mav_params, _depth_adp_params);
			fz_sp = _depth_mrac.update(_u, _w, _q, depth, nu_h, Fb_z, depth_sp, dt,
						   _mav_params, _depth_adp_params, _fz_min, _fz_max, _delta_fz_pch);

			// 速度参考（暂仍保持你之前的占位，后续可接 RC / 任务规划）
			const float v_sp = 0.f;
			const float V_meas = std::sqrt(_u * _u + _w * _w);
			const float Fb_x = _speed_mrac.compute_baseline(V_meas, v_sp, _mav_params, _speed_adp_params);
			fx_sp = _speed_mrac.update(_u, _w, _q, Fb_x, v_sp, dt,
						   _mav_params, _speed_adp_params, _fx_min, _fx_max, _delta_fx_pch);

			_last_fx_sp = fx_sp;
			_last_fz_sp = fz_sp;

		} else {
			_delta_fx_pch = 0.0f;
			_delta_fz_pch = 0.0f;

			if (!in_stab) {
				_last_fx_sp = 0.0f;
				_last_fz_sp = 0.0f;
			}
		}

		vehicle_thrust_setpoint_s thrust_sp{};
		thrust_sp.timestamp = now;
		thrust_sp.timestamp_sample = now;
		thrust_sp.xyz[0] = fx_sp;
		thrust_sp.xyz[1] = 0.f;
		thrust_sp.xyz[2] = fz_sp;
		_hydro_thrust_sp_pub.publish(thrust_sp);

		_was_in_stab = in_stab;
	}

	vehicle_attitude_setpoint_s att_sp{};
	att_sp.timestamp = now;
	att_sp.roll_body = constrain_finite(_manual_control_setpoint.roll * _manual_roll_max,
					    -_manual_roll_max, _manual_roll_max);
	att_sp.pitch_body = constrain_finite(_manual_control_setpoint.pitch * _manual_pitch_max,
					     -_manual_pitch_max, _manual_pitch_max);
	att_sp.yaw_body = NAN;
	att_sp.yaw_sp_move_rate = 0.f;
	att_sp.thrust_body[0] = _last_fx_sp;
	att_sp.thrust_body[1] = 0.f;
	att_sp.thrust_body[2] = _last_fz_sp;
	_attitude_sp_pub.publish(att_sp);

	perf_end(_loop_perf);
}

/**
 * @brief PX4 模块启动入口，创建模块对象并注册调度回调。
 *
 * @param argc CLI 参数数量，本函数当前不解析额外参数。
 * @param argv CLI 参数数组，本函数当前不解析额外参数。
 * @return PX4_OK 表示启动成功；PX4_ERROR 表示对象创建或初始化失败。
 *
 * @usage 由 `hydro_pos_control start` 命令间接调用。
 */
int HydroPositionControl::task_spawn(int argc, char *argv[])
{
	HydroPositionControl *instance = new HydroPositionControl();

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
 * @brief 处理模块自定义 CLI 命令。
 *
 * @param argc CLI 参数数量。
 * @param argv CLI 参数数组。
 * @return 当前没有自定义命令，始终打印 usage 并返回其结果。
 *
 * @usage 当用户输入非 start/stop/status 等默认命令时由 ModuleBase 调用。
 */
int HydroPositionControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

/**
 * @brief 打印 hydro_pos_control 模块用法说明。
 *
 * @param reason 可选错误原因；非空时先打印警告。
 * @return 0 表示 usage 打印完成。
 *
 * @usage CLI 参数错误或用户请求帮助时调用。
 */
int HydroPositionControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
HydroPositionControl.

- RC roll/pitch input -> hydro_attitude_setpoint roll/pitch angle setpoint
- Depth controller output -> hydro_thrust_setpoint z force setpoint
- Speed controller output -> hydro_thrust_setpoint x force setpoint
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("hydro_pos_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

/**
 * @brief hydro_pos_control 的 C 链接 CLI 入口。
 *
 * @param argc CLI 参数数量。
 * @param argv CLI 参数数组。
 * @return ModuleBase::main 的返回值，表示命令执行结果。
 *
 * @usage PX4 shell 执行 `hydro_pos_control ...` 时进入该函数，再分发到 start/stop/status/custom_command。
 */
extern "C" __EXPORT int hydro_pos_control_main(int argc, char *argv[])
{
	return HydroPositionControl::main(argc, argv);
}
