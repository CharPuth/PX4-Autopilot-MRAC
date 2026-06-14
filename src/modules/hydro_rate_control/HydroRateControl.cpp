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

#include "HydroRateControl.hpp"

#include <px4_platform_common/log.h>

using matrix::Vector3f;

HydroRateControl::HydroRateControl() : ModuleParams(nullptr), ScheduledWorkItem(MODULE_NAME,
			px4::wq_configurations::rate_ctrl)
{
	_loop_perf = perf_alloc(PC_ELAPSED, MODULE_NAME ": cycle");
}

HydroRateControl::~HydroRateControl()
{
	perf_free(_loop_perf);
}

bool HydroRateControl::init()
{
	_vehicle_angular_velocity_sub.registerCallback();
	return true;
}

int HydroRateControl::parameters_update()
{
	updateParams();

	_rate_control.setPidGains(
		Vector3f(_param_hy_pr_p.get(), _param_hy_rr_p.get(), _param_hy_yr_p.get()),
		Vector3f(_param_hy_pr_i.get(), _param_hy_rr_i.get(), _param_hy_yr_i.get()),
		Vector3f(_param_hy_pr_d.get(), _param_hy_rr_d.get(), _param_hy_yr_d.get())
	);

	_rate_control.setIntegratorLimit(
		Vector3f(_param_hy_pr_imax.get(), _param_hy_rr_imax.get(), _param_hy_yr_imax.get())
	);

	return 0;
}

void HydroRateControl::Run()
{
	perf_begin(_loop_perf);

	if (should_exit()) {
		_vehicle_angular_velocity_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	// parameter updates
	if (_parameter_update_sub.updated()) {
		parameter_update_s p{};
		_parameter_update_sub.copy(&p);
		parameters_update();
	}

	// status (mode gating)
	_vehicle_status_sub.update(&_vehicle_status);

	vehicle_angular_velocity_s ang_vel{};

	if (!_vehicle_angular_velocity_sub.update(&ang_vel)) {
		perf_end(_loop_perf);
		return;
	}

	const float dt = math::constrain((ang_vel.timestamp_sample - _last_run) * 1e-6f, 0.0002f, 0.02f);
	_last_run = ang_vel.timestamp_sample;

	// battery scaling (must remain, thrust only)
	battery_status_s bat{};

	if (_battery_status_sub.update(&bat)) {
		if (_param_hy_bat_scale_en.get() && PX4_ISFINITE(bat.scale) && bat.scale > 0.f) {
			_battery_scale = bat.scale;

		} else {
			_battery_scale = 1.f;
		}
	}

	// only run in STAB (manual handled by hydro_pos_control)
	if (_vehicle_status.nav_state != vehicle_status_s::NAVIGATION_STATE_STAB) {
		// publish zero to avoid stale outputs
		_hydro_thrust_setpoint = {};
		_hydro_torque_setpoint = {};
		_hydro_thrust_setpoint.timestamp = hrt_absolute_time();
		_hydro_torque_setpoint.timestamp = _hydro_thrust_setpoint.timestamp;
		_hydro_thrust_setpoint_pub.publish(_hydro_thrust_setpoint);
		_hydro_torque_setpoint_pub.publish(_hydro_torque_setpoint);
		perf_end(_loop_perf);
		return;
	}

	if (!_rates_sp_sub.update(&_rates_sp)) {
		// no new setpoint
		perf_end(_loop_perf);
		return;
	}

	const Vector3f rates(ang_vel.xyz);
	const Vector3f rates_sp(_rates_sp.roll, _rates_sp.pitch, _rates_sp.yaw);

	// PX4 RateControl returns normalized torque by design; here we treat it as our torque command and limit it
	const Vector3f angular_accel{};
	const bool landed = false;
	Vector3f torque_sp = _rate_control.update(rates, rates_sp, angular_accel, dt, landed);

	// torque physical limits (Nm)
	torque_sp(0) = math::constrain(torque_sp(0), _param_hy_tx_min.get(), _param_hy_tx_max.get());
	torque_sp(1) = math::constrain(torque_sp(1), _param_hy_ty_min.get(), _param_hy_ty_max.get());
	torque_sp(2) = math::constrain(torque_sp(2), _param_hy_tz_min.get(), _param_hy_tz_max.get());

	_hydro_torque_setpoint.timestamp = hrt_absolute_time();
	_hydro_torque_setpoint.xyz[0] = torque_sp(0);
	_hydro_torque_setpoint.xyz[1] = torque_sp(1);
	_hydro_torque_setpoint.xyz[2] = torque_sp(2);

	// thrust physical pass-through (N), apply limits then battery scale
	Vector3f thrust_sp(_rates_sp.thrust_body);
	thrust_sp(0) = math::constrain(thrust_sp(0), _param_hy_fx_min.get(), _param_hy_fx_max.get());
	thrust_sp(1) = math::constrain(thrust_sp(1), _param_hy_fy_min.get(), _param_hy_fy_max.get());
	thrust_sp(2) = math::constrain(thrust_sp(2), _param_hy_fz_min.get(), _param_hy_fz_max.get());

	thrust_sp *= _battery_scale;

	_hydro_thrust_setpoint.timestamp = _hydro_torque_setpoint.timestamp;
	_hydro_thrust_setpoint.xyz[0] = thrust_sp(0);
	_hydro_thrust_setpoint.xyz[1] = thrust_sp(1);
	_hydro_thrust_setpoint.xyz[2] = thrust_sp(2);

	_hydro_torque_setpoint_pub.publish(_hydro_torque_setpoint);
	_hydro_thrust_setpoint_pub.publish(_hydro_thrust_setpoint);

	perf_end(_loop_perf);
}

int HydroRateControl::task_spawn(int argc, char *argv[])
{
	HydroRateControl *instance = new HydroRateControl();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;
	return PX4_ERROR;
}

int HydroRateControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int HydroRateControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
MRES Hydro rate controller (STAB-only): consumes hydro_rates_setpoint and outputs hydro_torque_setpoint (Nm) + hydro_thrust_setpoint (N).
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("hydro_rate_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int hydro_rate_control_main(int argc, char *argv[])
{
	return HydroRateControl::main(argc, argv);
}
