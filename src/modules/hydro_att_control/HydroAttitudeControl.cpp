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

/**
 * @brief 构造 HydroAttitudeControl 模块对象。
 *
 * @usage task_spawn() 中 new 模块实例时调用；初始化工作队列、性能计数器，并把参数写入控制器。
 * @param 无。
 * @return 无。
 */
HydroAttitudeControl::HydroAttitudeControl() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME ": cycle"))
{
	parameters_update();
}

/**
 * @brief 析构 HydroAttitudeControl 模块对象。
 *
 * @usage 模块退出或启动失败清理时调用；释放性能计数器。
 * @param 无。
 * @return 无。
 */
HydroAttitudeControl::~HydroAttitudeControl()
{
	perf_free(_loop_perf);
}

/**
 * @brief 初始化姿态订阅回调。
 *
 * @usage task_spawn() 创建实例后调用；注册 vehicle_attitude 回调，让姿态更新触发 Run()。
 * @param 无。
 * @return true 表示初始化成功，false 表示回调注册失败。
 */
bool HydroAttitudeControl::init()
{
	if (!_att_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

/**
 * @brief 更新 roll/pitch/yaw 姿态控制器参数。
 *
 * @usage 构造函数和 parameter_update 到来时调用；参数来自 PX4 参数系统，角速度上限从 deg/s 转为 rad/s。
 * @param 无。
 * @return 无。
 */
void HydroAttitudeControl::parameters_update()
{
	_roll_ctrl.set_time_constant(_param_hy_r_tc.get());
	_roll_ctrl.set_max_rate(radians(_param_hy_r_rmax.get()));

	_pitch_ctrl.set_time_constant(_param_hy_p_tc.get());
	_pitch_ctrl.set_max_rate_pos(radians(_param_hy_p_rmax_pos.get()));
	_pitch_ctrl.set_max_rate_neg(radians(_param_hy_p_rmax_neg.get()));

	_yaw_ctrl.set_max_rate(radians(_param_hy_y_rmax.get()));
}

/**
 * @brief 姿态控制主循环。
 *
 * @usage 由 vehicle_attitude 更新或 20ms 备用调度触发；MANUAL 下遥控杆直接生成目标角速率，STAB 下由 roll/pitch 角度目标计算目标角速率，其它模式不发布。
 * @param 无。
 * @return 无。
 */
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

		float dt = 0.f; ///< 本轮控制周期，单位 s。
		static constexpr float DT_MIN = 0.002f; ///< 控制周期下限，避免异常小 dt。
		static constexpr float DT_MAX = 0.04f; ///< 控制周期上限，避免长时间未调度导致控制突变。

		vehicle_attitude_s att{}; ///< 本轮读取到的当前姿态消息。

		if (_att_sub.copy(&att)) {
			dt = math::constrain((att.timestamp_sample - _last_run) * 1e-6f, DT_MIN, DT_MAX);
			_last_run = att.timestamp_sample;
			_R = matrix::Quatf(att.q);
		}

		if (dt < DT_MIN || dt > DT_MAX) {
			const hrt_abstime time_now_us = hrt_absolute_time(); ///< 无新姿态样本时使用的当前系统时间。
			dt = math::constrain((time_now_us - _last_run) * 1e-6f, DT_MIN, DT_MAX);
			_last_run = time_now_us;
		}

		const matrix::Eulerf euler_angles(_R); ///< 当前姿态欧拉角，用于 roll/pitch 姿态误差计算。

		_vehicle_status_sub.update(&_vehicle_status);
		_manual_control_setpoint_sub.update(&_manual_control_setpoint);

		// 订阅来自 HydroPositionControl 的 attitude setpoint（含 thrust_body，用于逐层传递期望力）
		if (_att_sp_sub.update(&_att_sp)) {
			// keep latest
		}

		const bool rate_manual_mode = (_vehicle_status.nav_state ==
					       vehicle_status_s::NAVIGATION_STATE_MANUAL); ///< 角速度手动模式。
		const bool stabilized_mode = (_vehicle_status.nav_state ==
					      vehicle_status_s::NAVIGATION_STATE_STAB); ///< 自稳模式。

		if (rate_manual_mode || stabilized_mode) {
			_rates_sp = {};
			_rates_sp.timestamp = hrt_absolute_time();

			// 逐层传递期望力：透传 thrust_body（由 HydroPositionControl 写入 hydro_attitude_setpoint.thrust_body）
			_rates_sp.thrust_body[0] = _att_sp.thrust_body[0];
			_rates_sp.thrust_body[1] = _att_sp.thrust_body[1];
			_rates_sp.thrust_body[2] = _att_sp.thrust_body[2];

			const float yaw_rate_max = radians(_param_hy_y_rmax.get()); ///< yaw 杆对应的最大 yaw 角速率，单位 rad/s。
			_rates_sp.yaw = math::constrain(_manual_control_setpoint.yaw * yaw_rate_max,
							-yaw_rate_max, yaw_rate_max);

			if (rate_manual_mode) {
				const float roll_rate_max = radians(
								    _param_hy_r_rmax.get()); ///< roll 杆对应的最大 roll 角速率，单位 rad/s。
				const float pitch_rate_max_pos = radians(_param_hy_p_rmax_pos.get()); ///< pitch 正向最大角速率，单位 rad/s。
				const float pitch_rate_max_neg = radians(
						_param_hy_p_rmax_neg.get()); ///< pitch 反向最大角速率幅值，单位 rad/s。

				_rates_sp.roll = math::constrain(_manual_control_setpoint.roll * roll_rate_max,
								 -roll_rate_max, roll_rate_max);

				if (_manual_control_setpoint.pitch >= 0.f) {
					_rates_sp.pitch = math::constrain(_manual_control_setpoint.pitch * pitch_rate_max_pos,
									  0.f, pitch_rate_max_pos);

				} else {
					_rates_sp.pitch = math::constrain(_manual_control_setpoint.pitch * pitch_rate_max_neg,
									  -pitch_rate_max_neg, 0.f);
				}


				_rates_sp.reset_integral = false;
				_rate_sp_pub.publish(_rates_sp);

			} else if (PX4_ISFINITE(_att_sp.roll_body) && PX4_ISFINITE(_att_sp.pitch_body)) {
				_roll_ctrl.control_roll(_att_sp.roll_body, 0.f, euler_angles.phi(), euler_angles.theta());
				_pitch_ctrl.control_pitch(_att_sp.pitch_body, 0.f, euler_angles.phi(), euler_angles.theta());

				_rates_sp.roll = _roll_ctrl.get_body_rate_setpoint();
				_rates_sp.pitch = _pitch_ctrl.get_body_rate_setpoint();
				_rates_sp.reset_integral = !_was_in_stab;
				_rate_sp_pub.publish(_rates_sp);
			}
		}

		_was_in_stab = stabilized_mode;
	}

	// backup schedule
	ScheduleDelayed(20_ms);

	perf_end(_loop_perf);
}

/**
 * @brief 创建并启动 HydroAttitudeControl 模块实例。
 *
 * @usage PX4 shell 执行 `hydro_att_control start` 时由 ModuleBase 调用。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return PX4_OK 表示启动成功，PX4_ERROR 表示对象创建或初始化失败。
 */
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

/**
 * @brief 处理 HydroAttitudeControl 自定义命令。
 *
 * @usage 当前模块没有自定义命令；收到未知命令时打印用法。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return print_usage() 的返回值。
 */
int HydroAttitudeControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

/**
 * @brief 打印 HydroAttitudeControl 模块用法。
 *
 * @usage 命令错误、help 或启动失败时调用。
 * @param reason 可选错误原因；不为空时先输出警告。
 * @return PX4_OK。
 */
int HydroAttitudeControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
hydro_att_control converts `hydro_attitude_setpoint` and current `vehicle_attitude` into `hydro_rates_setpoint`.

- MANUAL: RC roll/pitch/yaw sticks -> body rate setpoint.
- STAB: hydro_attitude_setpoint roll/pitch angles -> body rate setpoint; yaw rate setpoint is zero.
- thrust_body is passed through to keep the Position->Attitude->Rate pipeline.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("hydro_att_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

/**
 * @brief HydroAttitudeControl C 链接入口函数。
 *
 * @usage PX4 模块加载器通过符号 `hydro_att_control_main` 进入，再交给 ModuleBase::main() 处理 start/stop/status 等命令。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return ModuleBase::main() 的返回值。
 */
extern "C" __EXPORT int hydro_att_control_main(int argc, char *argv[])
{
	return HydroAttitudeControl::main(argc, argv);
}
