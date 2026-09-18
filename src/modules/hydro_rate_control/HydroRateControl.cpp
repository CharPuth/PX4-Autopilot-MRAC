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

static constexpr float ANGULAR_UPDATE_TIMEOUT_S{0.5f}; // vehicle_angular_velocity 最大允许断更时间，单位 s。
static constexpr uint8_t YAW_AXIS{2}; // RateControl 向量中机体系 yaw/z 轴的索引。

/**
 * @brief 构造 HydroRateControl 模块并加载初始控制参数。
 *
 * @usage task_spawn() 创建模块实例时调用。
 * @param 无。
 * @return 无。
 */
HydroRateControl::HydroRateControl() : ModuleParams(nullptr), ScheduledWorkItem(MODULE_NAME,
			px4::wq_configurations::rate_ctrl)
{
	_loop_perf = perf_alloc(PC_ELAPSED, MODULE_NAME ": cycle");
	parameters_update();
}

/**
 * @brief 释放 HydroRateControl 使用的性能计数器。
 *
 * @usage 模块退出或启动失败清理时调用。
 * @param 无。
 * @return 无。
 */
HydroRateControl::~HydroRateControl()
{
	perf_free(_loop_perf);
}

/**
 * @brief 注册角速度订阅回调。
 *
 * @usage task_spawn() 创建实例后调用，以 vehicle_angular_velocity 更新触发 Run()。
 * @param 无。
 * @return true 表示注册成功，false 表示注册失败。
 */
bool HydroRateControl::init()
{
	// 话题：vehicle_angular_velocity
	// 来源：陀螺仪/估计器发布的机体系角速度。
	// 用途：作为本模块的调度触发源，并作为角速度闭环反馈输入。
	if (!_vehicle_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

/**
 * @brief 更新三轴角速度控制器参数。
 *
 * @usage 构造模块和收到 parameter_update 时调用；按机体系 [roll, pitch, yaw] 顺序装载参数。
 * @param 无。
 * @return 0 表示参数已应用。
 */
int HydroRateControl::parameters_update()
{
	updateParams();

	// 参数：HY_RR_* / HY_PR_* / HY_YR_*
	// 来源：PX4参数系统，通常由QGroundControl或参数文件配置。
	// 用途：依次设置 roll/pitch/yaw 三个角速度轴的PID增益，Vector3f三个分量对应机体系x/y/z轴。
	_rate_control.setPidGains(
		Vector3f(_param_hy_rr_p.get(), _param_hy_pr_p.get(), _param_hy_yr_p.get()),
		Vector3f(_param_hy_rr_i.get(), _param_hy_pr_i.get(), _param_hy_yr_i.get()),
		Vector3f(_param_hy_rr_d.get(), _param_hy_pr_d.get(), _param_hy_yr_d.get())
	);

	// 参数：HY_RR_IMAX / HY_PR_IMAX / HY_YR_IMAX
	// 来源：PX4参数系统。
	// 用途：限制三轴角速度PID积分项，防止长时间误差造成积分饱和。
	_rate_control.setIntegratorLimit(
		Vector3f(_param_hy_rr_imax.get(), _param_hy_pr_imax.get(), _param_hy_yr_imax.get())
	);

	// 在 RateControl 外部计算 HY_*_FF 前馈，因此关闭库内部前馈，避免同一项重复叠加。
	_rate_control.setFeedForwardGain(Vector3f{});

	return 0;
}

/**
 * @brief 执行 HydroRateControl 的两模式控制循环。
 *
 * @usage 由 vehicle_angular_velocity 回调或20 ms备用调度触发；STAB执行角速度PID，MANUAL映射遥控器，
 * 其它模式发布零期望力矩。期望力统一由 HydroPositionControl 发布。
 * @param 无。
 * @return 无。
 */
void HydroRateControl::Run()
{
	if (should_exit()) {
		_vehicle_angular_velocity_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);
	const hrt_abstime now = hrt_absolute_time();

	// 参数变化时刷新 PID、前馈、Trim 和物理力矩限幅参数。
	if (_parameter_update_sub.updated()) {
		parameter_update_s parameter_update{};
		_parameter_update_sub.copy(&parameter_update);
		parameters_update();
	}

	_vehicle_status_sub.update(&_vehicle_status);
	const bool in_stab = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB); ///< 自稳闭环模式。
	const bool in_manual = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL); ///< 手动模式。
	const bool armed = (_vehicle_status.arming_state ==
			    vehicle_status_s::ARMING_STATE_ARMED); ///< 推进器允许执行控制量的解锁状态。

	_manual_control_setpoint_sub.update(&_manual_control_setpoint);
	const bool motor_output_enabled = armed && hydro_control::is_motor_output_enabled(
			_manual_control_setpoint.valid, _manual_control_setpoint.throttle);

	// 同时置正/负饱和会让 RateControl 的 yaw 误差在积分更新前归零。
	// 让_rate_control认为已经正、负同时饱和了，因此就会把误差清零。
	_rate_control.setPositiveSaturationFlag(YAW_AXIS, !motor_output_enabled);
	_rate_control.setNegativeSaturationFlag(YAW_AXIS, !motor_output_enabled);

	if (!motor_output_enabled) {
		// 电机关闭时清除全部角速度积分；RateControl 仍计算 P/D/前馈供舵机分配使用。
		_rate_control.resetIntegral();
	}

	if (!armed) {
		// 锁定时不调用 RateControl::update()，并持续清空三轴积分。
		_rate_control.resetIntegral();
		_hydro_torque_setpoint.xyz[0] = 0.f;
		_hydro_torque_setpoint.xyz[1] = 0.f;
		_hydro_torque_setpoint.xyz[2] = 0.f;

	} else if (in_stab) {
		// STAB 使用最后一帧 hydro_rates_setpoint；没有新消息时沿用缓存，避免角速度环被设定值频率降频。
		_rates_sp_sub.update(&_rates_sp);

		if (_rates_sp.reset_integral) {
			_rate_control.resetIntegral();
		}

		if (_vehicle_angular_velocity_sub.update(&_angular_velocity)) {

			DEV_TIMER_StartTimer(&_angular_update_timer, ANGULAR_UPDATE_TIMEOUT_S);

			const float dt = math::constrain((_angular_velocity.timestamp_sample - _last_run) * 1e-6f, 0.002f, 0.04f);
			_last_run = _angular_velocity.timestamp_sample;

			const Vector3f rates(_angular_velocity.xyz);        ///< 实际机体系角速度，单位 rad/s。
			const Vector3f rates_sp(_rates_sp.roll, _rates_sp.pitch, _rates_sp.yaw); ///< 目标机体系角速度，单位 rad/s。
			const Vector3f angular_accel(_angular_velocity.xyz_derivative); ///< D项使用的实际角加速度，单位 rad/s^2。
			const Vector3f pid_output = _rate_control.update(rates, rates_sp, angular_accel, dt,
						    !motor_output_enabled);
			const Vector3f feedforward = Vector3f(_param_hy_rr_ff.get(), _param_hy_pr_ff.get(),
							      _param_hy_yr_ff.get()).emult(rates_sp) ;

			const float control_tx = math::constrain(pid_output(0) + feedforward(0), -_param_hy_tx_lim.get(),
						 _param_hy_tx_lim.get());
			const float control_ty = math::constrain(pid_output(1) + feedforward(1), -_param_hy_ty_lim.get(),
						 _param_hy_ty_lim.get());
			const float control_tz = math::constrain(pid_output(2) + feedforward(2), -_param_hy_tz_lim.get(),
						 _param_hy_tz_lim.get());

			Vector3f control_u{}; ///< 三轴按对称物理限值约束后的控制量。

			if (PX4_ISFINITE(control_tx) && PX4_ISFINITE(control_ty) && PX4_ISFINITE(control_tz)) {
				control_u = {control_tx, control_ty, control_tz};
			}

			// Hydro专用Trim为对应轴物理力矩限值的归一化比例，只影响hydro_torque_setpoint。
			control_u(0) += _param_hy_trim_roll.get() * _param_hy_tx_lim.get();
			control_u(1) += _param_hy_trim_pitch.get() * _param_hy_ty_lim.get();
			control_u(2) += _param_hy_trim_yaw.get() * _param_hy_tz_lim.get();

			_hydro_torque_setpoint.xyz[0] = math::constrain(control_u(0), -_param_hy_tx_lim.get(), _param_hy_tx_lim.get());
			_hydro_torque_setpoint.xyz[1] = math::constrain(control_u(1), -_param_hy_ty_lim.get(), _param_hy_ty_lim.get());
			_hydro_torque_setpoint.xyz[2] = math::constrain(control_u(2), -_param_hy_tz_lim.get(), _param_hy_tz_lim.get());

			// Roll->Yaw 前馈，用于补偿滚转产生的反向偏航；仍在归一化域内计算和限幅。
			_hydro_torque_setpoint.xyz[2] = math::constrain(_hydro_torque_setpoint.xyz[2] - _param_hy_rll_to_yaw_ff.get() *
							_hydro_torque_setpoint.xyz[0], -_param_hy_tz_lim.get(), _param_hy_tz_lim.get());

		}

		if (DEV_TIMER_TimeOut(&_angular_update_timer)) {   // 说明已经没有vehicle_angular_velocity更新了。

			_rate_control.resetIntegral();
			_hydro_torque_setpoint.xyz[0] = _param_hy_trim_roll.get() * _param_hy_tx_lim.get();
			_hydro_torque_setpoint.xyz[1] = _param_hy_trim_pitch.get() * _param_hy_ty_lim.get();
			_hydro_torque_setpoint.xyz[2] = _param_hy_trim_yaw.get() * _param_hy_tz_lim.get();
		}

	} else if (in_manual) {
		_rate_control.resetIntegral();

		_hydro_torque_setpoint.xyz[0] = math::constrain(_manual_control_setpoint.roll, -1.f, 1.f) * _param_hy_tx_lim.get();
		_hydro_torque_setpoint.xyz[1] = math::constrain(_manual_control_setpoint.aux1, -1.f, 1.f) * _param_hy_ty_lim.get();
		_hydro_torque_setpoint.xyz[2] = math::constrain(_manual_control_setpoint.yaw, -1.f, 1.f) * _param_hy_tz_lim.get();

	} else {
		// 除 STAB/MANUAL 外不允许产生期望力矩，零初始化消息会覆盖下游缓存。
		_rate_control.resetIntegral();
		_hydro_torque_setpoint.xyz[0] = _param_hy_trim_roll.get() * _param_hy_tx_lim.get();
		_hydro_torque_setpoint.xyz[1] = _param_hy_trim_pitch.get() * _param_hy_ty_lim.get();
		_hydro_torque_setpoint.xyz[2] = _param_hy_trim_yaw.get() * _param_hy_tz_lim.get();
	}

	_hydro_torque_setpoint.timestamp = now;
	_hydro_torque_setpoint.timestamp_sample = DEV_TIMER_TimeOut(&_angular_update_timer) ? now :
			_angular_velocity.timestamp_sample;
	_hydro_torque_setpoint_pub.publish(_hydro_torque_setpoint);

	ScheduleDelayed(20_ms);  // 仅作为超时检查和 MANUAL/模式处理的备用调度
	perf_end(_loop_perf);
}

/**
 * @brief 创建并启动 HydroRateControl 模块实例。
 *
 * @usage PX4 shell执行 `hydro_rate_control start` 时由 ModuleBase 调用。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return PX4_OK 表示启动成功，PX4_ERROR 表示创建或初始化失败。
 */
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

/**
 * @brief 处理 HydroRateControl 自定义命令。
 *
 * @usage 当前没有自定义命令，收到未知命令时打印模块用法。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return print_usage() 的返回值。
 */
int HydroRateControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

/**
 * @brief 打印 HydroRateControl 模块说明和命令用法。
 *
 * @usage help、未知命令或启动失败时调用。
 * @param reason 可选错误原因；非空时先输出警告。
 * @return 0。
 */
int HydroRateControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
MRES Hydro rate controller:
- STAB consumes hydro_rates_setpoint and runs the angular-rate PID controller.
- MANUAL maps RC sticks directly to physical torque setpoints.
- Other navigation states publish zero torque setpoints.
- HydroPositionControl is the only hydro_thrust_setpoint publisher.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("hydro_rate_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

/**
 * @brief HydroRateControl 模块的 C 链接入口。
 *
 * @usage PX4模块加载器调用后转交 ModuleBase::main() 处理 start/stop/status。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return ModuleBase::main() 的返回值。
 */
extern "C" __EXPORT int hydro_rate_control_main(int argc, char *argv[])
{
	return HydroRateControl::main(argc, argv);
}
