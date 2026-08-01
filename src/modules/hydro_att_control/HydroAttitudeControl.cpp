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

#include <lib/mathlib/mathlib.h>

using namespace time_literals;

static constexpr float MIN_COORDINATED_TURN_SPEED_M_S{0.1f}; ///< 协调转弯公式允许的最小分母，防止低速除零。
static constexpr hrt_abstime ATTITUDE_INPUT_TIMEOUT{100_ms}; ///< vehicle_attitude 允许的最大消息年龄。
static constexpr hrt_abstime CONTROL_INPUT_TIMEOUT{500_ms}; ///< 遥控、姿态目标和 Hydro 速度允许的最大消息年龄。

/**
 * @brief 判断 PX4 本地单调时钟时间戳是否仍在允许年龄内。
 *
 * @usage 仅用于由本机 hrt_absolute_time() 时钟域生成的 uORB timestamp；不能传入 UTC、GPS 或未对齐的外部时钟。
 * @param message_timestamp 消息发布时间，单位 us，必须与 now 同属 PX4 启动后的 hrt 时钟域。
 * @param now 本轮调用 hrt_absolute_time() 得到的当前时间，单位 us。
 * @param timeout 允许的最大消息年龄，单位 us。
 * @return true 表示时间戳非零、不在未来且消息年龄未超过 timeout；否则返回 false。
 */
static bool is_timestamp_fresh(hrt_abstime message_timestamp, hrt_abstime now, hrt_abstime timeout)
{
	return message_timestamp != 0 && now >= message_timestamp && (now - message_timestamp) <= timeout;
}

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
 * @usage 构造函数和 parameter_update 到来时调用；参数来自 PX4 参数系统，角速度参数直接使用 rad/s。
 * @param 无。
 * @return 无。
 */
void HydroAttitudeControl::parameters_update()
{
	// Roll 姿态外环按 roll_rate_sp = (roll_sp - roll) / HY_R_TC 生成欧拉角速度目标。
	// 时间常数越小响应越快、越激进；越大响应越慢。完成机体系转换后，目标角速度限制在
	// [-HY_R_RMAX, +HY_R_RMAX]。HY_R_RMAX 直接以 rad/s 存储并传入控制器。
	_roll_ctrl.set_time_constant(_param_hy_r_tc.get());
	_roll_ctrl.set_max_rate(_param_hy_r_rmax.get());

	// Pitch 姿态外环按 pitch_rate_sp = (pitch_sp - pitch) / HY_P_TC 生成欧拉角速度目标。
	// HY_P_RMAX_POS 和 HY_P_RMAX_NEG 分别限制正、负方向的机体角速度；NEG 参数存的是
	// 负方向上限的正幅值，单位均为 rad/s，因此实际范围为 [-HY_P_RMAX_NEG, +HY_P_RMAX_POS]。
	_pitch_ctrl.set_time_constant(_param_hy_p_tc.get());
	_pitch_ctrl.set_max_rate_pos(_param_hy_p_rmax_pos.get());
	_pitch_ctrl.set_max_rate_neg(_param_hy_p_rmax_neg.get());

	// Yaw 不按偏航角误差和时间常数控制；该上限只约束协调转弯控制器生成的 yaw 机体角速度。
	// HY_Y_RMAX 直接以 rad/s 存储并传入控制器。
	_yaw_ctrl.set_max_rate(_param_hy_y_rmax.get());
}

/**
 * @brief 发布 Hydro 三轴角速度目标。
 *
 * @usage Run() 在控制输入有效时发布计算结果，在输入无效、过期或模式不允许时发布零目标并请求重置积分。
 * @param body_rates_setpoint FRD 机体系三轴目标角速度，顺序为 roll、pitch、yaw，单位 rad/s。
 * @param reset_integral true 表示 HydroRateControl 应在消费该消息时清空角速度环积分。
 * @param now 当前单调时钟时间，单位 us，同时作为消息发布时间。
 * @return 无；输出通过 hydro_rates_setpoint uORB 话题发布。
 */
void HydroAttitudeControl::publish_rates_setpoint(const matrix::Vector3f &body_rates_setpoint, bool reset_integral,
		hrt_abstime now)
{
	_rates_sp = {};
	_rates_sp.timestamp = now;
	_rates_sp.roll = body_rates_setpoint(0);
	_rates_sp.pitch = body_rates_setpoint(1);
	_rates_sp.yaw = body_rates_setpoint(2);
	_rates_sp.reset_integral = reset_integral;
	_rate_sp_pub.publish(_rates_sp);
}

/**
 * @brief 姿态控制主循环。
 *
 * @usage 由 vehicle_attitude 更新或 20ms 备用调度触发；STAB/MANUAL 下生成目标角速率，输入失效时发布零目标。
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

	// 姿态更新立即执行；20 ms 备用调度用于参数、模式和输入超时处理。
	if (_att_sub.updated() || (hrt_elapsed_time(&_last_run) > 20_ms)) {

		if (_parameter_update_sub.updated()) {
			parameter_update_s pupdate{};
			_parameter_update_sub.copy(&pupdate);
			updateParams();
			parameters_update();
		}

		const hrt_abstime now = hrt_absolute_time();
		_last_run = now;

		vehicle_attitude_s att{}; ///< 本轮读取到的当前姿态消息。
		const bool attitude_available = _att_sub.copy(&att);
		const bool attitude_fresh = attitude_available
					    && is_timestamp_fresh(att.timestamp, now, ATTITUDE_INPUT_TIMEOUT);
		const bool attitude_finite = attitude_available && PX4_ISFINITE(att.q[0]) && PX4_ISFINITE(att.q[1])
					     && PX4_ISFINITE(att.q[2]) && PX4_ISFINITE(att.q[3]);

		if (attitude_fresh && attitude_finite) {
			// vehicle_attitude.timestamp 与 now 同属本机 hrt 时钟；timestamp_sample 只表示姿态所基于的采样时刻。
			_R = matrix::Quatf(att.q);
		}

		_manual_control_setpoint_sub.update(&_manual_control_setpoint);
		_hydro_velocity_sub.update(&_hydro_velocity);
		_att_sp_sub.update(&_att_sp);

		// 这些 timestamp 均由 PX4 本机 hrt_absolute_time() 写入，可与本轮 now 直接比较。
		const bool manual_yaw_valid = _manual_control_setpoint.valid && PX4_ISFINITE(_manual_control_setpoint.yaw)
					      && is_timestamp_fresh(_manual_control_setpoint.timestamp, now,
							      CONTROL_INPUT_TIMEOUT);
		const float manual_yaw = manual_yaw_valid ? math::constrain(_manual_control_setpoint.yaw, -1.f, 1.f) : 0.f;

		_vehicle_status_sub.update(&_vehicle_status);
		const bool in_stab = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB);
		const bool in_manual = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL);

		const bool attitude_setpoint_fresh = is_timestamp_fresh(_att_sp.timestamp, now, CONTROL_INPUT_TIMEOUT);
		const bool attitude_setpoint_valid = attitude_setpoint_fresh && PX4_ISFINITE(_att_sp.roll_body)
						     && PX4_ISFINITE(_att_sp.pitch_body);

		if ((in_stab || in_manual) && attitude_fresh && attitude_finite && attitude_setpoint_valid) {
			const matrix::Eulerf euler_angles(_R); ///< 当前姿态欧拉角，用于 roll/pitch 姿态误差计算。

			const float configured_min_speed = _param_hy_airspd_stall.get();
			const float configured_max_speed = _param_hy_airspd_max.get();
			const float minimum_model_speed = PX4_ISFINITE(configured_min_speed) ?
							  fmaxf(configured_min_speed, MIN_COORDINATED_TURN_SPEED_M_S) :
							  MIN_COORDINATED_TURN_SPEED_M_S;
			const float maximum_model_speed = PX4_ISFINITE(configured_max_speed) ?
							  fmaxf(configured_max_speed, minimum_model_speed) : minimum_model_speed;
			const bool velocity_fresh = is_timestamp_fresh(_hydro_velocity.timestamp, now, CONTROL_INPUT_TIMEOUT);
			const bool velocity_valid = velocity_fresh && PX4_ISFINITE(_hydro_velocity.speed_squared)
						    && _hydro_velocity.speed_squared >= 0.f;
			const float measured_speed = velocity_valid ? sqrtf(_hydro_velocity.speed_squared) : 0.f;
			// HY_AIRSPD_STALL 是协调转弯模型的最低有效速度，而不是低速时强行代入的虚拟速度。
			// 先用原始实测速度判定模型是否有效，只有达到门槛后才做上下限约束。
			const bool coordinated_turn_enabled = velocity_valid && PX4_ISFINITE(measured_speed)
							      && measured_speed > minimum_model_speed;
			const float coordinated_turn_speed = coordinated_turn_enabled ?
							     math::constrain(measured_speed, minimum_model_speed, maximum_model_speed) :
							     minimum_model_speed;
			const float coordinated_roll_setpoint = coordinated_turn_enabled ? _att_sp.roll_body : 0.f;

			_roll_ctrl.control_roll(_att_sp.roll_body, _yaw_ctrl.get_euler_rate_setpoint(), euler_angles.phi(),
						euler_angles.theta());
			_pitch_ctrl.control_pitch(_att_sp.pitch_body, _yaw_ctrl.get_euler_rate_setpoint(), euler_angles.phi(),
						  euler_angles.theta());
			_yaw_ctrl.control_yaw(coordinated_roll_setpoint, _pitch_ctrl.get_euler_rate_setpoint(),
					      euler_angles.phi(), euler_angles.theta(), coordinated_turn_speed);

			matrix::Vector3f body_rates_setpoint(_roll_ctrl.get_body_rate_setpoint(),
							     _pitch_ctrl.get_body_rate_setpoint(),
							     _yaw_ctrl.get_body_rate_setpoint());

			// manual_control_setpoint.yaw 的正方向就是 FRD 正 yaw；STAB 与 MANUAL 必须使用同一符号约定。
			body_rates_setpoint(2) = math::constrain(body_rates_setpoint(2)
						 + manual_yaw * _param_hy_man_yr_max.get(),
						 -_param_hy_y_rmax.get(), _param_hy_y_rmax.get());
			publish_rates_setpoint(body_rates_setpoint, false, now);

		} else {
			// 模式不允许或任一关键输入过期时，显式覆盖 HydroRateControl 的旧目标并清空积分。
			publish_rates_setpoint(matrix::Vector3f{}, true, now);
		}
	}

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

- STAB: hydro_attitude_setpoint roll/pitch angles -> body rate setpoint.
- yaw rate combines coordinated-turn control with the RC yaw input.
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
