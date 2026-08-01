/****************************************************************************
 *
 *   Copyright (c) 2013-2022 PX4 Development Team. All rights reserved.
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

#pragma once

#include <drivers/drv_hrt.h>

#include "hydro_pitch_controller.h"
#include "hydro_roll_controller.h"
#include "hydro_yaw_controller.h"

#include <lib/perf/perf_counter.h>
#include <matrix/math.hpp>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/hydro_velocity.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>

using namespace time_literals;

class HydroAttitudeControl final : public ModuleBase<HydroAttitudeControl>, public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	/**
	 * @brief 构造水下姿态控制模块对象。
	 *
	 * @usage 由 task_spawn() 创建模块实例时调用；初始化模块基类、工作队列、性能计数器，并加载一次控制参数。
	 * @param 无。
	 * @return 无。
	 */
	HydroAttitudeControl();

	/**
	 * @brief 析构水下姿态控制模块对象。
	 *
	 * @usage 模块退出或启动失败清理对象时调用；释放性能计数器。
	 * @param 无。
	 * @return 无。
	 */
	~HydroAttitudeControl() override;

	/**
	 * @brief 创建并启动模块实例。
	 *
	 * @usage PX4 shell 执行 `hydro_att_control start` 时由 ModuleBase 调用。
	 * @param argc 命令行参数数量。
	 * @param argv 命令行参数数组。
	 * @return PX4_OK 表示启动成功，PX4_ERROR 表示启动失败。
	 */
	static int task_spawn(int argc, char *argv[]);

	/**
	 * @brief 处理模块自定义命令。
	 *
	 * @usage 当前模块没有额外自定义命令，未知命令会转到 print_usage()。
	 * @param argc 命令行参数数量。
	 * @param argv 命令行参数数组。
	 * @return print_usage() 的返回值。
	 */
	static int custom_command(int argc, char *argv[]);

	/**
	 * @brief 打印模块帮助信息。
	 *
	 * @usage PX4 shell 输入错误命令、`help` 或模块启动失败时调用。
	 * @param reason 可选错误原因；为空时只打印模块说明。
	 * @return PX4_OK。
	 */
	static int print_usage(const char *reason = nullptr);

	/**
	 * @brief 初始化模块调度回调。
	 *
	 * @usage task_spawn() 创建实例后调用；注册 vehicle_attitude 回调，让姿态更新触发控制循环。
	 * @param 无。
	 * @return true 表示初始化成功，false 表示回调注册失败。
	 */
	bool init();

private:
	/**
	 * @brief 姿态控制主循环。
	 *
	 * @usage 由 vehicle_attitude 回调或备用调度触发；STAB 模式下生成 hydro_rates_setpoint。
	 * @param 无。
	 * @return 无。
	 */
	void Run() override;

	/**
	 * @brief 刷新姿态控制器参数。
	 *
	 * @usage 构造函数和 parameter_update 到来时调用；把 PX4 参数写入 roll/pitch/yaw 控制器。
	 * @param 无。
	 * @return 无。
	 */
	void parameters_update();

	/**
	 * @brief 发布 Hydro 三轴角速度目标。
	 *
	 * @usage Run() 在控制输入有效时发布计算结果，在输入无效、过期或模式不允许时发布零目标并请求重置积分。
	 * @param body_rates_setpoint FRD 机体系三轴目标角速度，顺序为 roll、pitch、yaw，单位 rad/s。
	 * @param reset_integral true 表示 HydroRateControl 应在消费该消息时清空角速度环积分。
	 * @param now 当前单调时钟时间，单位 us，同时作为消息发布时间。
	 * @return 无；输出通过 hydro_rates_setpoint uORB 话题发布。
	 */
	void publish_rates_setpoint(const matrix::Vector3f &body_rates_setpoint, bool reset_integral, hrt_abstime now);

	uORB::SubscriptionCallbackWorkItem _att_sub{this, ORB_ID(vehicle_attitude)}; ///< 当前机体姿态订阅，更新时触发 Run()。
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s}; ///< 参数更新订阅，最多 1Hz 检查一次。

	// 来自 HydroPositionControl 的目标姿态。
	uORB::Subscription _att_sp_sub{ORB_ID(hydro_attitude_setpoint)}; ///< roll/pitch 期望姿态缓存来源。

	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)}; ///< 当前导航模式，用于判断 STAB 模式。
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)}; ///< yaw 遥控器杆量输入。
	uORB::Subscription _hydro_velocity_sub{ORB_ID(hydro_velocity)}; ///< 协调转弯使用的机体速度平方输入。

	// 发布给 HydroRateControl 的目标角速率（同样是 hydro_rates_setpoint）
	uORB::Publication<vehicle_rates_setpoint_s> _rate_sp_pub{ORB_ID(hydro_rates_setpoint)}; ///< 三轴目标角速率输出。

	vehicle_attitude_setpoint_s _att_sp{}; ///< 最新 hydro_attitude_setpoint；当前控制只使用 roll/pitch 角度目标。
	vehicle_rates_setpoint_s _rates_sp{}; ///< 本模块生成的 hydro_rates_setpoint 输出缓存。
	vehicle_status_s _vehicle_status{}; ///< 当前 vehicle_status 缓存。
	manual_control_setpoint_s _manual_control_setpoint{}; ///< 当前 yaw 遥控器输入缓存。
	hydro_velocity_s _hydro_velocity{}; ///< 最新速度平方及其发布时间，速度单位换算后为 m/s。

	matrix::Dcmf _R{matrix::eye<float, 3>()}; ///< 当前姿态旋转矩阵，用于得到 Euler roll/pitch。
	perf_counter_t _loop_perf; ///< Run() 周期性能计数器。
	hrt_abstime _last_run{0}; ///< 上一次姿态样本或备用调度时间戳，单位 us。

	DEFINE_PARAMETERS(
		// coordinated-turn airspeed estimate
		(ParamFloat<px4::params::HY_AIRSPD_MAX>) _param_hy_airspd_max, ///< 最大空速，单位 m/s。
		(ParamFloat<px4::params::HY_AIRSPD_STALL>) _param_hy_airspd_stall, ///< 失速空速，单位 m/s。

		// attitude controller time constants and max rates
		(ParamFloat<px4::params::HY_R_TC>) _param_hy_r_tc, ///< roll 姿态 P 控制时间常数，单位 s。
		(ParamFloat<px4::params::HY_R_RMAX>)
		_param_hy_r_rmax, ///< roll 最大目标角速率，单位 rad/s。

		(ParamFloat<px4::params::HY_P_TC>) _param_hy_p_tc, ///< pitch 姿态 P 控制时间常数，单位 s。
		(ParamFloat<px4::params::HY_P_RMAX_POS>)
		_param_hy_p_rmax_pos, ///< pitch 正向最大目标角速率，单位 rad/s。
		(ParamFloat<px4::params::HY_P_RMAX_NEG>)
		_param_hy_p_rmax_neg, ///< pitch 反向最大目标角速率幅值，单位 rad/s。

		(ParamFloat<px4::params::HY_Y_RMAX>) _param_hy_y_rmax, ///< yaw 最大目标角速率，单位 rad/s。
		(ParamFloat<px4::params::HY_MAN_YR_MAX>) _param_hy_man_yr_max ///< yaw 杆量最大目标角速率，单位 rad/s。
	)

	RollController _roll_ctrl; ///< roll 角度到 roll 角速率的姿态控制器。
	PitchController _pitch_ctrl; ///< pitch 角度到 pitch 角速率的姿态控制器。
	YawController _yaw_ctrl; ///< 根据 roll/pitch 姿态和估计空速计算协调转弯 yaw 角速率。
};
