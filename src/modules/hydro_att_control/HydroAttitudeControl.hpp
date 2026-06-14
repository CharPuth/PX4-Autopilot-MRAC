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
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>

using namespace time_literals;

class HydroAttitudeControl final : public ModuleBase<HydroAttitudeControl>, public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	HydroAttitudeControl();
	~HydroAttitudeControl() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;
	void parameters_update();

	uORB::SubscriptionCallbackWorkItem _att_sub{this, ORB_ID(vehicle_attitude)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// 来自 HydroPositionControl 的目标姿态与推力（通过 hydro_attitude_setpoint 话题传递）
	uORB::Subscription _att_sp_sub{ORB_ID(hydro_attitude_setpoint)};

	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};

	// 发布给 HydroRateControl 的目标角速率（同样是 hydro_rates_setpoint）
	uORB::Publication<vehicle_rates_setpoint_s> _rate_sp_pub{ORB_ID(hydro_rates_setpoint)};

	vehicle_attitude_setpoint_s _att_sp{};
	vehicle_rates_setpoint_s _rates_sp{};
	vehicle_status_s _vehicle_status{};
	manual_control_setpoint_s _manual_control_setpoint{};

	matrix::Dcmf _R{matrix::eye<float, 3>()};
	perf_counter_t _loop_perf;
	hrt_abstime _last_run{0};

	DEFINE_PARAMETERS(
		// attitude controller time constants and max rates
		(ParamFloat<px4::params::HY_R_TC>) _param_hy_r_tc,
		(ParamFloat<px4::params::HY_R_RMAX>) _param_hy_r_rmax,

		(ParamFloat<px4::params::HY_P_TC>) _param_hy_p_tc,
		(ParamFloat<px4::params::HY_P_RMAX_POS>) _param_hy_p_rmax_pos,
		(ParamFloat<px4::params::HY_P_RMAX_NEG>) _param_hy_p_rmax_neg,

		(ParamFloat<px4::params::HY_Y_RMAX>) _param_hy_y_rmax,

		// STAB yaw stick-rate add
		(ParamFloat<px4::params::HY_MAN_YR_MAX>) _param_man_yr_max
	)

	RollController _roll_ctrl;
	PitchController _pitch_ctrl;
	YawController _yaw_ctrl;
};
