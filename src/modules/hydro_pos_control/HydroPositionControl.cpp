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
#include <uORB/topics/vehicle_status.h>

using math::radians;

HydroPositionControl::HydroPositionControl() :
	ModuleParams(nullptr),
	WorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME ": cycle"))
{
}

HydroPositionControl::~HydroPositionControl()
{
	perf_free(_loop_perf);
}

bool HydroPositionControl::init()
{
	// 通过订阅回调保持模块被调度运行
	if (!_debug_vect_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

static float constrain_finite(float v, float min_v, float max_v)
{
	if (!PX4_ISFINITE(v)) {
		return 0.f;
	}

	return math::constrain(v, min_v, max_v);
}

void HydroPositionControl::_update_cached_params_from_param_system()
{
	// 从 PX4 参数系统读取参数，并缓存到本模块成员变量。
	//
	// 目的：
	// - Run() 内部不直接堆叠大量 param.get()，保证主控制逻辑更清晰；
	// - MRAC 算法库不直接读参数：由模块层负责读取、缓存、并在调用 update() 时传入与限幅。
	//
	// 注意：这里更新的是“缓存”，并不做行为控制；控制逻辑仍在 Run() 的模式分支里。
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

	// MANUAL limits
	_fx_man_min = _param_hy_fx_man_min.get();
	_fx_man_max = _param_hy_fx_man_max.get();
	_fz_man_min = _param_hy_fz_man_min.get();
	_fz_man_max = _param_hy_fz_man_max.get();
	_tx_man_min = _param_hy_tx_man_min.get();
	_tx_man_max = _param_hy_tx_man_max.get();
	_ty_man_min = _param_hy_ty_man_min.get();
	_ty_man_max = _param_hy_ty_man_max.get();
	_tz_man_min = _param_hy_tz_man_min.get();
	_tz_man_max = _param_hy_tz_man_max.get();

	// STAB yaw rate limit
	_yaw_rate_max = radians(_param_hy_yaw_r_max.get());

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

void HydroPositionControl::Run()
{
	if (should_exit()) {   // 检查是否要退出。如果系统要求这个模块停止工作，
		_debug_vect_sub.unregisterCallback(); // 就把回调取消，
		exit_and_cleanup();                   // 然后收尾退出。
		return;
	}

	perf_begin(_loop_perf);   // 开始给这次循环计时。

	// 用 debug_vect 更新触发调度，x/y/z 作为当前的位置测量。
	if (_debug_vect_sub.update(&_debug_vect)) {
		// 本次控制循环时间戳（us）。用于 uORB 消息的 timestamp/timestamp_sample。
		const hrt_abstime now = hrt_absolute_time();

		// 始终更新飞行状态（用于模式判断）
		_vehicle_status_sub.update(&_vehicle_status);

		// 参数更新
		if (_parameter_update_sub.updated()) {
			parameter_update_s param_update{};
			_parameter_update_sub.copy(&param_update);
			updateParams();
			_update_cached_params_from_param_system();
		}

		_ensure_cached_params_initialized();

		// dt (s)
		float dt = 0.f;
		static constexpr float DT_MIN = 0.01f;
		static constexpr float DT_MAX = 0.05f;

		// 优先使用 debug_vect 的采样时间戳计算控制周期。
		const hrt_abstime ts = (_debug_vect.timestamp != 0) ? _debug_vect.timestamp : now;

		if ((_last_ctrl_ts != 0) && (ts > _last_ctrl_ts)) {
			dt = math::constrain((ts - _last_ctrl_ts) * 1e-6f, DT_MIN, DT_MAX);
			_last_ctrl_ts = ts;

		} else {
			dt = math::constrain((now - _last_ctrl_ts) * 1e-6f, DT_MIN, DT_MAX);
			_last_ctrl_ts = now;
		}


		// =====================
		// debug_vect 位置 -> 微分速度：u,w (body FRD) 与 hdot
		// =====================
		_vehicle_attitude_sub.update(&_vehicle_attitude);
		_vehicle_angular_velocity_sub.update(&_vehicle_angular_velocity);

		const bool debug_position_valid = PX4_ISFINITE(_debug_vect.x)
						  && PX4_ISFINITE(_debug_vect.y)
						  && PX4_ISFINITE(_debug_vect.z);
		const bool attitude_valid = PX4_ISFINITE(_vehicle_attitude.q[0])
					    && PX4_ISFINITE(_vehicle_attitude.q[1])
					    && PX4_ISFINITE(_vehicle_attitude.q[2])
					    && PX4_ISFINITE(_vehicle_attitude.q[3])
					    && (fabsf(_vehicle_attitude.q[0]) + fabsf(_vehicle_attitude.q[1])
						+ fabsf(_vehicle_attitude.q[2]) + fabsf(_vehicle_attitude.q[3]) > 0.5f);
		_q = PX4_ISFINITE(_vehicle_angular_velocity.xyz[1]) ? _vehicle_angular_velocity.xyz[1] : NAN;

		if (debug_position_valid) {
			_h = _debug_vect.z;

			const bool vx_ready = _debug_x_deriv.OneDimesionCalc(DEBUG_POSITION_DERIVATIVE_WINDOW, _debug_vect.x, ts,
					      _pos_jump_gate) != 0;
			const bool vy_ready = _debug_y_deriv.OneDimesionCalc(DEBUG_POSITION_DERIVATIVE_WINDOW, _debug_vect.y, ts,
					      _pos_jump_gate) != 0;
			const bool vz_ready = _debug_z_deriv.OneDimesionCalc(DEBUG_POSITION_DERIVATIVE_WINDOW, _debug_vect.z, ts,
					      _pos_jump_gate) != 0;

			if (vx_ready && vy_ready && vz_ready && attitude_valid) {
				const matrix::Vector3f v_ned(_debug_x_deriv._vel, _debug_y_deriv._vel, _debug_z_deriv._vel);
				const matrix::Dcmf R_nb{matrix::Quatf(_vehicle_attitude.q)};
				const matrix::Vector3f v_body = R_nb.transpose() * v_ned;

				_u = v_body(0);
				_w = v_body(2);
				_hdot = _debug_z_deriv._vel;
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
		// 模式分支：MANUAL / STAB
		// =====================
		_manual_control_setpoint_sub.update(&_manual_control_setpoint);
		_hydro_allocate_message_sub.update(&_hydro_allocate_message);

		const bool in_manual = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL);
		const bool in_stab = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB);

		if (in_manual) {
			// ---------------------
			// MANUAL: 直接输出“非归一化”的力/力矩（由参数限幅），交给 HydroAllocator 做控制分配
			// ---------------------
			const float fx_cmd = constrain_finite(_manual_control_setpoint.throttle * _fx_man_max, _fx_man_min, _fx_man_max);
			const float fz_cmd = constrain_finite(_manual_control_setpoint.pitch * _fz_man_max, _fz_man_min, _fz_man_max);

			const float tx_cmd = constrain_finite(_manual_control_setpoint.roll * _tx_man_max, _tx_man_min, _tx_man_max);
			const float ty_cmd = constrain_finite(_manual_control_setpoint.pitch * _ty_man_max, _ty_man_min, _ty_man_max);
			const float tz_cmd = constrain_finite(_manual_control_setpoint.yaw * _tz_man_max, _tz_man_min, _tz_man_max);

			vehicle_thrust_setpoint_s thrust_sp{};
			thrust_sp.timestamp = now;
			thrust_sp.timestamp_sample = now;
			thrust_sp.xyz[0] = fx_cmd;
			thrust_sp.xyz[1] = 0.f;
			thrust_sp.xyz[2] = fz_cmd;
			_hydro_thrust_sp_pub.publish(thrust_sp);

			vehicle_torque_setpoint_s torque_sp{};
			torque_sp.timestamp = now;
			torque_sp.timestamp_sample = now;
			torque_sp.xyz[0] = tx_cmd;
			torque_sp.xyz[1] = ty_cmd;
			torque_sp.xyz[2] = tz_cmd;
			_hydro_torque_sp_pub.publish(torque_sp);

		} else if (in_stab) {
			// ---------------------
			// STAB: 深度/速度由 MRAC 输出“力”给分配；yaw 只给目标角速度，不给目标角度
			// ---------------------

			// yaw rate setpoint (rad/s), limited by HY_YAW_R_MAX
			const float yaw_rate_sp = constrain_finite(_manual_control_setpoint.yaw * _yaw_rate_max, -_yaw_rate_max, _yaw_rate_max);

			vehicle_attitude_setpoint_s att_sp{};
			att_sp.timestamp = now;
			att_sp.yaw_body = NAN;                 // 不控制 yaw 角度
			att_sp.yaw_sp_move_rate = yaw_rate_sp; // 只控制 yaw 角速度 (rad/s)
			_attitude_sp_pub.publish(att_sp);

			// 深度/速度
			if (PX4_ISFINITE(_h) && PX4_ISFINITE(_hdot) && PX4_ISFINITE(_u) && PX4_ISFINITE(_w) && PX4_ISFINITE(_q)
			    && PX4_ISFINITE(_vehicle_attitude.q[0]) && PX4_ISFINITE(_vehicle_attitude.q[1])
			    && PX4_ISFINITE(_vehicle_attitude.q[2]) && PX4_ISFINITE(_vehicle_attitude.q[3])) {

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
				float fz_sp = _depth_mrac.update(_u, _w, _q, depth, nu_h, Fb_z, depth_sp, dt,
								 _mav_params, _depth_adp_params, _fz_min, _fz_max, _delta_fz_pch);

				// 速度参考（暂仍保持你之前的占位，后续可接 RC / 任务规划）
				const float v_sp = 0.f;
				const float V_meas = (PX4_ISFINITE(_u) && PX4_ISFINITE(_w)) ? std::sqrt(_u * _u + _w * _w) : 0.f;
				const float Fb_x = _speed_mrac.compute_baseline(V_meas, v_sp, _mav_params, _speed_adp_params);
				float fx_sp = _speed_mrac.update(_u, _w, _q, Fb_x, v_sp, dt,
								 _mav_params, _speed_adp_params, _fx_min, _fx_max, _delta_fx_pch);

				_last_fx_sp = fx_sp;
				_last_fz_sp = fz_sp;

				vehicle_thrust_setpoint_s thrust_sp{};
				thrust_sp.timestamp = now;
				thrust_sp.timestamp_sample = now;
				thrust_sp.xyz[0] = fx_sp;
				thrust_sp.xyz[1] = 0.f;
				thrust_sp.xyz[2] = fz_sp;
				_hydro_thrust_sp_pub.publish(thrust_sp);
			}
		}

		// NOTE: 这里不再保留旧的“任务1：遥控器 -> 姿态目标值”的无条件发布，避免与模式分支冲突。
	}

	perf_end(_loop_perf);
}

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

int HydroPositionControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int HydroPositionControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
HydroPositionControl.

- Task 1: RC input -> attitude setpoint
- Task 2: depth control (input: mavros debug_value) -> z force setpoint
- Task 3: speed control (input: mavros debug_value position derivative) -> x force setpoint
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("hydro_pos_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

/* 这个函数 hydro_pos_control_main 是一个 命令行接口（CLI）的入口函数，
 * 用于处理用户通过命令行输入的参数和命令，并调用相应的功能函数（如启动、停止、查询状态等）。
 *
 */

extern "C" __EXPORT int hydro_pos_control_main(int argc, char *argv[])
{
	return HydroPositionControl::main(argc, argv);
}
