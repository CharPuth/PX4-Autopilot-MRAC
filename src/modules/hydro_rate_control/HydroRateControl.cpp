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

static float map_manual_stick_to_output(float stick, float min_v, float max_v)
{
	if (!PX4_ISFINITE(stick)) {
		return 0.f;
	}

	const float limited_stick = math::constrain(stick, -1.f, 1.f);
	const float scale = (limited_stick >= 0.f) ? max_v : -min_v;

	return math::constrain(limited_stick * scale, min_v, max_v);
}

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
	// 话题：vehicle_angular_velocity
	// 来源：陀螺仪/估计器发布的机体系角速度。
	// 用途：作为本模块的调度触发源，并作为角速度闭环反馈输入。
	_vehicle_angular_velocity_sub.registerCallback();
	return true;
}

int HydroRateControl::parameters_update()
{
	updateParams();

	// 参数：HY_PR_* / HY_RR_* / HY_YR_*
	// 来源：PX4参数系统，通常由QGroundControl或参数文件配置。
	// 用途：设置pitch/roll/yaw三个角速度轴的PID增益；当前实现把PID输出当作物理力矩命令的基础量。
	_rate_control.setPidGains(
		Vector3f(_param_hy_pr_p.get(), _param_hy_rr_p.get(), _param_hy_yr_p.get()),
		Vector3f(_param_hy_pr_i.get(), _param_hy_rr_i.get(), _param_hy_yr_i.get()),
		Vector3f(_param_hy_pr_d.get(), _param_hy_rr_d.get(), _param_hy_yr_d.get())
	);

	// 参数：HY_PR_IMAX / HY_RR_IMAX / HY_YR_IMAX
	// 来源：PX4参数系统。
	// 用途：限制三轴角速度PID积分项，防止长时间误差造成积分饱和。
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

	// 话题：parameter_update
	// 来源：PX4参数系统 / QGroundControl参数写入。
	// 用途：参数变化时刷新HY_*增益、限幅和电池补偿开关。
	if (_parameter_update_sub.updated()) {
		parameter_update_s p{};
		_parameter_update_sub.copy(&p);
		parameters_update();
	}

	// 话题：vehicle_status
	// 来源：commander。
	// 用途：读取当前导航状态；MANUAL用于力/力矩手动直通，ACRO/STAB用于角速度闭环。
	_vehicle_status_sub.update(&_vehicle_status);

	vehicle_angular_velocity_s ang_vel{};

	// 话题：vehicle_angular_velocity
	// 来源：传感器/估计器角速度链路。
	// 用途：提供三轴实际角速度rates，并用timestamp_sample计算控制周期dt。
	if (!_vehicle_angular_velocity_sub.update(&ang_vel)) {
		perf_end(_loop_perf);
		return;
	}

	const float dt = math::constrain((ang_vel.timestamp_sample - _last_run) * 1e-6f, 0.0002f, 0.02f);
	_last_run = ang_vel.timestamp_sample;

	// 话题：battery_status
	// 来源：电池驱动 / power模块。
	// 用途：读取battery_status.scale；当HY_BAT_SCALE_EN启用时，只对推力命令做电压补偿，不缩放力矩。
	battery_status_s bat{};

	if (_battery_status_sub.update(&bat)) {
		// 参数：HY_BAT_SCALE_EN
		// 来源：PX4参数系统。
		// 用途：启用/关闭电池电压补偿；补偿因子来自battery_status.scale。
		if (_param_hy_bat_scale_en.get() && PX4_ISFINITE(bat.scale) && bat.scale > 0.f) {
			_battery_scale = bat.scale;

		} else {
			_battery_scale = 1.f;
		}
	}

	const bool torque_manual_mode = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	const bool rate_manual_mode = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL);
	const bool stabilized_mode = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB);

	if (torque_manual_mode) {
		_manual_control_setpoint_sub.update(&_manual_control_setpoint);

		_hydro_thrust_setpoint = {};
		_hydro_torque_setpoint = {};

		const hrt_abstime now = hrt_absolute_time();
		_hydro_thrust_setpoint.timestamp = now;
		_hydro_thrust_setpoint.timestamp_sample = ang_vel.timestamp_sample;
		_hydro_thrust_setpoint.xyz[0] = map_manual_stick_to_output(_manual_control_setpoint.throttle,
						_param_hy_fx_min.get(), _param_hy_fx_max.get());
		_hydro_thrust_setpoint.xyz[1] = 0.f;
		_hydro_thrust_setpoint.xyz[2] = map_manual_stick_to_output(_manual_control_setpoint.pitch,
						_param_hy_fz_min.get(), _param_hy_fz_max.get());

		Vector3f thrust_sp(_hydro_thrust_setpoint.xyz);
		thrust_sp *= _battery_scale;
		_hydro_thrust_setpoint.xyz[0] = thrust_sp(0);
		_hydro_thrust_setpoint.xyz[1] = thrust_sp(1);
		_hydro_thrust_setpoint.xyz[2] = thrust_sp(2);

		_hydro_torque_setpoint.timestamp = now;
		_hydro_torque_setpoint.timestamp_sample = ang_vel.timestamp_sample;
		_hydro_torque_setpoint.xyz[0] = map_manual_stick_to_output(_manual_control_setpoint.roll,
						_param_hy_tx_min.get(), _param_hy_tx_max.get());
		_hydro_torque_setpoint.xyz[1] = 0.f;
		_hydro_torque_setpoint.xyz[2] = map_manual_stick_to_output(_manual_control_setpoint.yaw,
						_param_hy_tz_min.get(), _param_hy_tz_max.get());

		_hydro_thrust_setpoint_pub.publish(_hydro_thrust_setpoint);
		_hydro_torque_setpoint_pub.publish(_hydro_torque_setpoint);
		perf_end(_loop_perf);
		return;
	}

	if (!rate_manual_mode && !stabilized_mode) {
		perf_end(_loop_perf);
		return;
	}

	// 话题：hydro_rates_setpoint
	// 来源：hydro_att_control发布的机体系目标角速度和推力前馈。
	// 用途：ACRO/STAB下roll/pitch/yaw作为角速度闭环目标；STAB下thrust_body作为物理推力前馈传递给HydroAllocator。
	if (!_rates_sp_sub.update(&_rates_sp)) {
		// no new setpoint
		perf_end(_loop_perf);
		return;
	}

	if (_rates_sp.reset_integral) {
		_rate_control.resetIntegral();
	}

	const Vector3f rates(ang_vel.xyz);
	const Vector3f rates_sp(_rates_sp.roll, _rates_sp.pitch, _rates_sp.yaw);

	// PX4 RateControl returns normalized torque by design; here we treat it as our torque command and limit it
	const Vector3f angular_accel{};
	const bool landed = false;
	Vector3f torque_sp = _rate_control.update(rates, rates_sp, angular_accel, dt, landed);

	// 参数：HY_RT_TX_MIN/MAX、HY_RT_TY_MIN/MAX、HY_RT_TZ_MIN/MAX
	// 来源：PX4参数系统。
	// 用途：把角速度PID输出限制为HydroAllocator可消费的物理力矩范围，单位N*m。
	torque_sp(0) = math::constrain(torque_sp(0), _param_hy_tx_min.get(), _param_hy_tx_max.get());
	torque_sp(1) = math::constrain(torque_sp(1), _param_hy_ty_min.get(), _param_hy_ty_max.get());
	torque_sp(2) = math::constrain(torque_sp(2), _param_hy_tz_min.get(), _param_hy_tz_max.get());

	_hydro_torque_setpoint.timestamp = hrt_absolute_time();
	_hydro_torque_setpoint.xyz[0] = torque_sp(0);
	_hydro_torque_setpoint.xyz[1] = torque_sp(1);
	_hydro_torque_setpoint.xyz[2] = torque_sp(2);

	// 参数：HY_RT_FX_MIN/MAX、HY_RT_FY_MIN/MAX、HY_RT_FZ_MIN/MAX
	// 来源：PX4参数系统。
	// 用途：限制hydro_rates_setpoint.thrust_body透传出来的物理推力范围，单位N。
	Vector3f thrust_sp(_rates_sp.thrust_body);

	if (rate_manual_mode) {
		thrust_sp.zero();
	}

	thrust_sp(0) = math::constrain(thrust_sp(0), _param_hy_fx_min.get(), _param_hy_fx_max.get());
	thrust_sp(1) = math::constrain(thrust_sp(1), _param_hy_fy_min.get(), _param_hy_fy_max.get());
	thrust_sp(2) = math::constrain(thrust_sp(2), _param_hy_fz_min.get(), _param_hy_fz_max.get());

	thrust_sp *= _battery_scale;

	_hydro_thrust_setpoint.timestamp = _hydro_torque_setpoint.timestamp;
	_hydro_thrust_setpoint.xyz[0] = thrust_sp(0);
	_hydro_thrust_setpoint.xyz[1] = thrust_sp(1);
	_hydro_thrust_setpoint.xyz[2] = thrust_sp(2);

	// 话题：hydro_torque_setpoint
	// 来源：本模块发布。
	// 用途：向HydroAllocator发送三轴物理力矩命令[roll, pitch, yaw]，单位N*m。
	_hydro_torque_setpoint_pub.publish(_hydro_torque_setpoint);

	// 话题：hydro_thrust_setpoint
	// 来源：本模块发布。
	// 用途：向HydroAllocator发送三轴物理推力命令[Fx, Fy, Fz]，单位N。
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
MRES Hydro rate controller: MANUAL maps sticks directly to force/torque setpoints; ACRO/STAB consumes hydro_rates_setpoint and outputs torque setpoints.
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
