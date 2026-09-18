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

#pragma once

#include <lib/rate_control/rate_control.hpp>
#include <lib/algorithm/HydroMotorState.hpp>
#include <lib/algorithm/timer.h>
#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/perf/perf_counter.h>
#include <matrix/math.hpp>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

using namespace time_literals;

class HydroRateControl final : public ModuleBase<HydroRateControl>, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	HydroRateControl();
	~HydroRateControl() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;

	uORB::SubscriptionCallbackWorkItem _vehicle_angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _rates_sp_sub{ORB_ID(hydro_rates_setpoint)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	uORB::Publication<vehicle_torque_setpoint_s> _hydro_torque_setpoint_pub{ORB_ID(hydro_torque_setpoint)};

	vehicle_rates_setpoint_s _rates_sp{};
	manual_control_setpoint_s _manual_control_setpoint{};
	vehicle_status_s _vehicle_status{};
	vehicle_angular_velocity_s _angular_velocity{};

	vehicle_torque_setpoint_s _hydro_torque_setpoint{};

	DEV_TIMER_t _angular_update_timer{};
	perf_counter_t _loop_perf;
	hrt_abstime _last_run{0};

	DEFINE_PARAMETERS(
		// rate pid (treat as physical torque controller)
		(ParamFloat<px4::params::HY_PR_P>) _param_hy_pr_p,
		(ParamFloat<px4::params::HY_PR_I>) _param_hy_pr_i,
		(ParamFloat<px4::params::HY_PR_D>) _param_hy_pr_d,
		(ParamFloat<px4::params::HY_PR_IMAX>) _param_hy_pr_imax,

		(ParamFloat<px4::params::HY_RR_P>) _param_hy_rr_p,
		(ParamFloat<px4::params::HY_RR_I>) _param_hy_rr_i,
		(ParamFloat<px4::params::HY_RR_D>) _param_hy_rr_d,
		(ParamFloat<px4::params::HY_RR_IMAX>) _param_hy_rr_imax,

		(ParamFloat<px4::params::HY_YR_P>) _param_hy_yr_p,
		(ParamFloat<px4::params::HY_YR_I>) _param_hy_yr_i,
		(ParamFloat<px4::params::HY_YR_D>) _param_hy_yr_d,
		(ParamFloat<px4::params::HY_YR_IMAX>) _param_hy_yr_imax,

		// 上传版在 RateControl 外部叠加的角速度前馈增益。
		(ParamFloat<px4::params::HY_RR_FF>) _param_hy_rr_ff,
		(ParamFloat<px4::params::HY_PR_FF>) _param_hy_pr_ff,
		(ParamFloat<px4::params::HY_YR_FF>) _param_hy_yr_ff,

		// Hydro专用三轴Trim，避免与固定翼控制共用PX4全局TRIM_*参数。
		(ParamFloat<px4::params::HY_TRIM_ROLL>) _param_hy_trim_roll,
		(ParamFloat<px4::params::HY_TRIM_PITCH>) _param_hy_trim_pitch,
		(ParamFloat<px4::params::HY_TRIM_YAW>) _param_hy_trim_yaw,
		(ParamFloat<px4::params::HY_RLL_TO_YAW_FF>) _param_hy_rll_to_yaw_ff,

		// HydroAllocator 使用的三轴对称物理力矩绝对限值，单位 N*m。
		(ParamFloat<px4::params::HY_RT_TX_LIM>) _param_hy_tx_lim,
		(ParamFloat<px4::params::HY_RT_TY_LIM>) _param_hy_ty_lim,
		(ParamFloat<px4::params::HY_RT_TZ_LIM>) _param_hy_tz_lim
	)

	RateControl _rate_control;

	int parameters_update();
};
