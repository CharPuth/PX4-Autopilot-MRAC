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

#include "HydroAttitudeControl.hpp"

using namespace time_literals;
using namespace matrix;

using math::constrain;
using math::radians;

HydroAttitudeControl::HydroAttitudeControl() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME ": cycle"))
{
	parameters_update();
}

HydroAttitudeControl::~HydroAttitudeControl()
{
	perf_free(_loop_perf);
}

bool HydroAttitudeControl::init()
{
	if (!_att_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void HydroAttitudeControl::parameters_update()
{
	_roll_ctrl.set_time_constant(_param_hy_r_tc.get());
	_roll_ctrl.set_max_rate(radians(_param_hy_r_rmax.get()));

	_pitch_ctrl.set_time_constant(_param_hy_p_tc.get());
	_pitch_ctrl.set_max_rate_pos(radians(_param_hy_p_rmax_pos.get()));
	_pitch_ctrl.set_max_rate_neg(radians(_param_hy_p_rmax_neg.get()));

	_yaw_ctrl.set_max_rate(radians(_param_hy_y_rmax.get()));
}

void HydroAttitudeControl::Run()
{
	if (should_exit()) {
		_att_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);

	// only run controller if attitude changed
	if (_att_sub.updated() || (hrt_elapsed_time(&_last_run) > 20_ms)) {

		// params update
		if (_parameter_update_sub.updated()) {
			parameter_update_s pupdate{};
			_parameter_update_sub.copy(&pupdate);
			updateParams();
			parameters_update();
		}

		float dt = 0.f;
		static constexpr float DT_MIN = 0.002f;
		static constexpr float DT_MAX = 0.04f;

		vehicle_attitude_s att{};

		if (_att_sub.copy(&att)) {
			dt = math::constrain((att.timestamp_sample - _last_run) * 1e-6f, DT_MIN, DT_MAX);
			_last_run = att.timestamp_sample;
			_R = matrix::Quatf(att.q);
		}

		if (dt < DT_MIN || dt > DT_MAX) {
			const hrt_abstime time_now_us = hrt_absolute_time();
			dt = math::constrain((time_now_us - _last_run) * 1e-6f, DT_MIN, DT_MAX);
			_last_run = time_now_us;
		}

		const matrix::Eulerf euler_angles(_R);

		_vehicle_status_sub.update(&_vehicle_status);
		_manual_control_setpoint_sub.update(&_manual_control_setpoint);

		// 订阅来自 HydroPositionControl 的 attitude setpoint（含 thrust_body，用于逐层传递期望力）
		if (_att_sp_sub.update(&_att_sp)) {
			// keep latest
		}

		const bool in_stab = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB);

		// 仅在 STAB 下做姿态环输出 rates_sp（其它模式下由上层决定是否启用）
		if (in_stab) {

			// reset integral passthrough
			_rates_sp.reset_integral = _att_sp.reset_integral;

			// 生成 body rate setpoint
			if (PX4_ISFINITE(_att_sp.roll_body) && PX4_ISFINITE(_att_sp.pitch_body)) {

				_roll_ctrl.control_roll(_att_sp.roll_body, _yaw_ctrl.get_euler_rate_setpoint(), euler_angles.phi(),
							euler_angles.theta());
				_pitch_ctrl.control_pitch(_att_sp.pitch_body, _yaw_ctrl.get_euler_rate_setpoint(), euler_angles.phi(),
							  euler_angles.theta());

				// yaw: 如果上层不控制角度（yaw_body=NaN），则控制器内部会使用当前 yaw 等效处理
				_yaw_ctrl.control_yaw(_att_sp.roll_body, _pitch_ctrl.get_euler_rate_setpoint(), euler_angles.phi(),
						      euler_angles.theta(),
						      0.f /*airspeed not used in this simplified hydro pipeline*/);

				Vector3f body_rates_setpoint(
					_roll_ctrl.get_body_rate_setpoint(),
					_pitch_ctrl.get_body_rate_setpoint(),
					_yaw_ctrl.get_body_rate_setpoint());

				// STAB 下 yaw 轴目标角速率可由遥控器修正：叠加并限幅
				body_rates_setpoint(2) += math::constrain(
								  _manual_control_setpoint.yaw * radians(_param_man_yr_max.get()),
								  -radians(_param_hy_y_rmax.get()),
								  radians(_param_hy_y_rmax.get()));

				_rates_sp.roll = body_rates_setpoint(0);
				_rates_sp.pitch = body_rates_setpoint(1);
				_rates_sp.yaw = body_rates_setpoint(2);

				// 逐层传递期望力：透传 thrust_body（由 HydroPositionControl 写入 hydro_attitude_setpoint.thrust_body）
				_rates_sp.thrust_body[0] = _att_sp.thrust_body[0];
				_rates_sp.thrust_body[1] = _att_sp.thrust_body[1];
				_rates_sp.thrust_body[2] = _att_sp.thrust_body[2];

				_rates_sp.timestamp = hrt_absolute_time();
				_rate_sp_pub.publish(_rates_sp);
			}
		}
	}

	// backup schedule
	ScheduleDelayed(20_ms);

	perf_end(_loop_perf);
}

int HydroAttitudeControl::task_spawn(int argc, char *argv[])
{
	HydroAttitudeControl *instance = new HydroAttitudeControl();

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

int HydroAttitudeControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int HydroAttitudeControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
hydro_att_control converts `hydro_attitude_setpoint` and current `vehicle_attitude` into `hydro_rates_setpoint`.

- STAB: attitude controllers -> body rate setpoint; yaw stick adds yaw rate.
- thrust_body is passed through to keep the Position->Attitude->Rate pipeline.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("hydro_att_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int hydro_att_control_main(int argc, char *argv[])
{
	return HydroAttitudeControl::main(argc, argv);
}
