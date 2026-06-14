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

HydroAllocator::~HydroAllocator()
{
	perf_free(_loop_perf);
}

bool
HydroAllocator::init()
{
	if (!_hydro_torque_setpoint_sub.registerCallback() || !_hydro_thrust_setpoint_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void
HydroAllocator::parameters_update(bool force)
{
	// Topic: parameter_update
	// Source: PX4 parameter system / QGroundControl parameter writes.
	// Use: refresh HY_* parameters so actuator channel mapping, limits and mode gains follow GCS changes.
	if (_parameter_update_sub.updated() || force) {
		// clear update
		parameter_update_s update;
		_parameter_update_sub.copy(&update);

		// update parameters from storage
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

SquareMatrix<float, 2> HydroAllocator::J_func(Vector2f x, NfParams p)
{
	float gamma = x(0);
	float T = x(1);

	SquareMatrix<float, 2> J;

	float qbar = 0.5f * p.v2;

	// 近似雅可比（匹配 matlab 模版）
	J(0, 0) = -qbar * _param_hy_wing_kl.get() * sinf(p.alpha0) + 2.0f * qbar * _param_hy_wing_kl.get() *
		  (p.alpha0 + gamma) * cosf(p.alpha0) + T * sinf(gamma);
	J(0, 1) = -cosf(gamma);
	J(1, 0) = qbar * _param_hy_wing_kl.get() * cosf(p.alpha0) + 2.0f * qbar * _param_hy_wing_kl.get() *
		  (p.alpha0 + gamma) * sinf(p.alpha0) + T * cosf(gamma);
	J(1, 1) = sinf(gamma);

	return J;
}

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
		inv(H, H_inv);
		Vector2f delta_x = - H_inv * g;

		if (delta_x.norm_squared() < 1e-12f) {
			break;
		}

		Vector2f x_new = x + delta_x;

		// 物理限幅：保留原有限幅逻辑，使用模块参数
		x_new(0) = math::constrain(x_new(0), - _param_hy_wing_max_a.get() * (float)M_PI / 180.0f,
					   _param_hy_wing_max_a.get() * (float)M_PI / 180.0f);
		float x1_max = math::constrain(_param_hy_th_max_gain.get() * (_manual_control_setpoint.throttle + 1.0f) * 0.5f,
					       0.0f, 1.0f) * _param_hy_rt_max_thrust.get();
		x_new(1) = math::constrain(x_new(1), 0.0f, x1_max);

		x = x_new;
	}

	x.copyTo(x_array);
}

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

	// Topic: hydro_torque_setpoint
	// Source: hydro_rate_control in closed-loop STAB flow; hydro_pos_control can also publish physical torque in manual/MRAC flows.
	// Use: desired body torque [roll, pitch, yaw] in N*m; allocator maps it into left/right hydro actuator demand.
	if (_hydro_torque_setpoint_sub.update(&_hydro_torque_setpoint_msg)) {
		;
	}

	// Topic: hydro_thrust_setpoint
	// Source: hydro_rate_control or hydro_pos_control.
	// Use: desired body force [Fx, Fy, Fz] in N; allocator uses Fx/Fz for underwater thruster and hydrofoil allocation.
	if (_hydro_thrust_setpoint_sub.update(&_hydro_thrust_setpoint_msg)) {
		;
	}

	// Topic: manual_control_setpoint
	// Source: RC/QGroundControl manual input.
	// Use: throttle/pitch enter allocate mode 2; aux channels gate hydrofoil output.
	_manual_control_setpoint_sub.copy(&_manual_control_setpoint);

	// Topic: vehicle_status
	// Source: commander.
	// Use: only enables hydrofoil outputs in STAB/ACRO/MANUAL, avoiding stale output in other nav states.
	_vehicle_status_sub.update(&_vehicle_status);

	// Topic: vehicle_attitude
	// Source: estimator attitude output.
	// Use: current pitch angle rotates body force demand into the hydrofoil allocation frame.
	_vehicle_attitude_sub.copy(&_vehicle_attitude);
	Eulerf euler_angles(Quatf(_vehicle_attitude.q));
	const float theta = euler_angles.theta();

	hydro_allocate_message_s hydro_allocate_message_msg{0};

	// ---------------- MATLAB allocation port ----------------
	// Expect hydro_thrust_setpoint/torque_setpoint already physical (N, Nm)
	const float Fx_cmd = _hydro_thrust_setpoint_msg.xyz[0];
	const float Fz_cmd = _hydro_thrust_setpoint_msg.xyz[2];
	const float L_cmd = _hydro_torque_setpoint_msg.xyz[0];
	const float N_cmd = _hydro_torque_setpoint_msg.xyz[2];

	// Use speed source (keep existing selection)
	float v2 = _param_hy_alt_speed.get() * _param_hy_alt_speed.get();

	if (_param_hy_speed_select.get() != 0) {
		debug_vect_s debug_vect_msg;

		// Topic: debug_vect
		// Source: selected external speed estimator/debug publisher.
		// Use: when HY_SPEED_SELECT enables measured speed, z carries V^2 for hydrofoil force calculation.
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

	// Parameters required by B matrix (from existing per-vehicle params)
	const float y1 =  _params.hy_vxrt_yaw_r[0];
	const float y2 =  _params.hy_vxrt_yaw_r[1];

	// Build B and tau_cmd for hydro actuators only. Pitch moment is left to the fixed-wing tail controller.
	SquareMatrix<float, 4> B;
	B.setZero();
	B(0, 0) = 1.f; B(0, 1) = 1.f;
	B(1, 2) = 1.f; B(1, 3) = 1.f;
	B(2, 2) = y1;  B(2, 3) = y2;
	B(3, 0) = -y1; B(3, 1) = -y2;

	Vector<float, 4> tau_cmd;
	tau_cmd(0) = Fx_cmd * cosf(theta) - Fz_cmd * sinf(theta);
	tau_cmd(1) = Fx_cmd * sinf(theta) + Fz_cmd * cosf(theta);
	tau_cmd(2) = L_cmd;
	tau_cmd(3) = N_cmd;

	// Solve u_m = B \ tau_cmd
	SquareMatrix<float, 4> B_inv;
	inv(B, B_inv);
	Vector<float, 4> u_m = B_inv * tau_cmd;

	const float Fxb1 = u_m(0);
	const float Fxb2 = u_m(1);
	const float Fzb1 = u_m(2);
	const float Fzb2 = u_m(3);

	// Wing solve with weighted LM
	_nf_params.alpha0 = theta;
	_nf_params.KL = _param_hy_wing_kl.get();
	_nf_params.v2 = v2;

	// weights (matlab behavior)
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

	// fill debug message
	hydro_allocate_message_msg.thrust_xz_control[0] = Fxb1;
	hydro_allocate_message_msg.thrust_xz_control[1] = Fzb1;
	hydro_allocate_message_msg.thrust_xz_control[2] = Fxb2;
	hydro_allocate_message_msg.thrust_xz_control[3] = Fzb2;
	hydro_allocate_message_msg.thrust_xz_limited[0] = Fxb1;
	hydro_allocate_message_msg.thrust_xz_limited[1] = Fzb1;
	hydro_allocate_message_msg.thrust_xz_limited[2] = Fxb2;
	hydro_allocate_message_msg.thrust_xz_limited[3] = Fzb2;
	hydro_allocate_message_msg.actuator_optimed[0] = x[0][0];
	hydro_allocate_message_msg.actuator_optimed[1] = x[1][0];
	hydro_allocate_message_msg.actuator_optimed[2] = x[0][1];
	hydro_allocate_message_msg.actuator_optimed[3] = x[1][1];

	// ---------------- actuator outputs (keep existing limiting) ----------------
	// normalize & constrain
	x[0][0] = math::constrain(x[0][0] / _param_hy_wing_max_a.get(), -1.f, 1.f);
	x[1][0] = math::constrain(x[1][0] / _param_hy_wing_max_a.get(), -1.f, 1.f);
	x[0][1] = math::constrain(x[0][1] / _param_hy_rt_max_thrust.get(), 0.f, 1.f);
	x[1][1] = math::constrain(x[1][1] / _param_hy_rt_max_thrust.get(), 0.f, 1.f);

	actuator_motors_s hydro_motors_msg{0};
	actuator_servos_s hydro_servos_msg{0};
	hydro_tilt_message_s hydro_tilt_message_msg{0};

	hydro_motors_msg.timestamp = hrt_absolute_time();
	hydro_motors_msg.timestamp_sample = _hydro_thrust_setpoint_msg.timestamp_sample;
	hydro_servos_msg.timestamp = hrt_absolute_time();
	hydro_servos_msg.timestamp_sample = _hydro_torque_setpoint_msg.timestamp_sample;

	// GCS params:
	// HY_FOIL_AUX selects which RC auxiliary channel enables hydrofoil output:
	//   0=disabled, 1..6=aux1..aux6, 7=always -1, 8=always 1.
	// HY_FOIL_AUXGAIN scales/reverses that enable channel.
	// HY_FOIL_THR is the enable threshold; output is active only above this value in manual-like nav states.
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

	if (foil_aux > _param_hy_foil_thr.get() && (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB
			|| _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_ACRO
			|| _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL)) {
		// HY_ALLOCATE_MODE:
		//   0 Normal/optimized: use the nonlinear optimizer result x[][] from Fx/Fz allocation.
		//   1 Fixed-foil: send allocated thruster force, but hold hydrofoil servos at HY_SV_L_FM/HY_SV_R_FM.
		//   2 Manual-mix: bypass optimizer output and mix RC throttle/pitch with yaw/roll torque commands.
		int32_t allocate_mode = _param_hy_allocate_mode.get();

		if (allocate_mode == 0) {
			// GCS params HY_RT0_IDX/HY_RT1_IDX map left/right thruster outputs to actuator_motors channels.
			// GCS params HY_SV0_IDX/HY_SV1_IDX map left/right hydrofoil servo outputs to actuator_servos channels.
			hydro_motors_msg.control[_params.hy_rt_idx[0] - 1] = x[0][1];
			hydro_motors_msg.control[_params.hy_rt_idx[1] - 1] = x[1][1];

			hydro_servos_msg.control[_params.hy_sv_idx[0] - 1] = x[0][0];
			hydro_servos_msg.control[_params.hy_sv_idx[1] - 1] = x[1][0];

		} else if (allocate_mode == 1) {
			// GCS param HY_RT_MAX_THRUST is the physical max thrust of one underwater thruster, used for normalization.
			// GCS params HY_SV_L_FM/HY_SV_R_FM are fixed normalized left/right hydrofoil servo commands.
			hydro_motors_msg.control[_params.hy_rt_idx[0] - 1] =
				math::constrain(Fxb1 / _param_hy_rt_max_thrust.get(), 0.f, 1.f);
			hydro_motors_msg.control[_params.hy_rt_idx[1] - 1] =
				math::constrain(Fxb2 / _param_hy_rt_max_thrust.get(), 0.f, 1.f);

			hydro_servos_msg.control[_params.hy_sv_idx[0] - 1] = _param_hy_sv_l_fm.get();
			hydro_servos_msg.control[_params.hy_sv_idx[1] - 1] = _param_hy_sv_r_fm.get();

		} else if (allocate_mode == 2) {
			// GCS param HY_ALCT_MT_MAN scales manual throttle into the common thruster command.
			// GCS param HY_ALCT_YAW_MAN scales yaw torque into differential thruster command.
			// GCS param HY_ALCT_SV_MAN scales manual pitch into the common hydrofoil servo command.
			// GCS param HY_ALCT_ROL_MAN scales roll torque into differential hydrofoil servo command.
			const float man_delta_motor = _hydro_torque_setpoint_msg.xyz[2] * _param_hy_alct_yaw_man.get();
			const float man_delta_servo = _hydro_torque_setpoint_msg.xyz[0] * _param_hy_alct_rol_man.get();
			const float man_manual_motor = (_manual_control_setpoint.throttle + 1.f) * 0.5f * _param_hy_alct_mt_man.get();
			const float man_manual_servo = _manual_control_setpoint.pitch * _param_hy_alct_sv_man.get();

			hydro_allocate_message_msg.man_delta_motor = man_delta_motor;
			hydro_allocate_message_msg.man_delta_servo = man_delta_servo;
			hydro_allocate_message_msg.man_manual_motor = man_manual_motor;
			hydro_allocate_message_msg.man_manual_servo = man_manual_servo;

			hydro_motors_msg.control[_params.hy_rt_idx[0] - 1] =
				math::constrain(man_manual_motor + man_delta_motor, 0.f, 1.f);
			hydro_motors_msg.control[_params.hy_rt_idx[1] - 1] =
				math::constrain(man_manual_motor - man_delta_motor, 0.f, 1.f);
			hydro_servos_msg.control[_params.hy_sv_idx[0] - 1] =
				math::constrain(man_manual_servo + man_delta_servo, -1.f, 1.f);
			hydro_servos_msg.control[_params.hy_sv_idx[1] - 1] =
				math::constrain(man_manual_servo - man_delta_servo, -1.f, 1.f);
		}
	}

	// Topic: hydro_motors
	// Source: this allocator.
	// Use: normalized left/right underwater thruster commands sent to the actuator output pipeline.
	_hydro_motors_pub.publish(hydro_motors_msg);

	// Topic: hydro_servos
	// Source: this allocator.
	// Use: normalized left/right hydrofoil servo commands sent to the actuator output pipeline.
	_hydro_servos_pub.publish(hydro_servos_msg);

	// Topic: hydro_allocate_message
	// Source: this allocator.
	// Use: debug/feedback message containing virtual force demand and optimized actuator state; hydro_pos_control reads it for residual/MRAC support.
	hydro_allocate_message_msg.timestamp = hrt_absolute_time();
	_hydro_allocate_message_pub.publish(hydro_allocate_message_msg);

	// Topic: hydro_tilt_message
	// Source: this allocator.
	// Use: keeps the verified published topic set available for logging/downstream tools; this branch does not compute tilt control.
	hydro_tilt_message_msg.timestamp = hrt_absolute_time();
	_hydro_tilt_message_pub.publish(hydro_tilt_message_msg);

	// backup schedule
	ScheduleDelayed(100_ms);

	perf_end(_loop_perf);
}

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

int HydroAllocator::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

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

extern "C" __EXPORT int hydro_allocator_main(int argc, char *argv[])
{
	return HydroAllocator::main(argc, argv);
}
