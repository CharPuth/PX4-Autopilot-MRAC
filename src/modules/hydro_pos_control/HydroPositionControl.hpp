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


/**
 * @file hy_pos_control_main.hpp
 * Implementation of various fixed-wing position level navigation/control modes.
 *
 * The implementation for the controllers is in a separate library. This class only
 * interfaces to the library.
 *
 * @author Lorenz Meier <lorenz@px4.io>
 * @author Thomas Gubler <thomasgubler@gmail.com>
 * @author Andreas Antener <andreas@uaventure.com>
 */

#ifndef HYDROPOSITIONCONTROL_HPP_
#define HYDROPOSITIONCONTROL_HPP_

#include <drivers/drv_hrt.h>

#include <lib/perf/perf_counter.h>

#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>

#include <uORB/topics/debug_value.h>
#include <uORB/topics/debug_vect.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_torque_setpoint.h>
#include <uORB/topics/hydro_allocate_message.h>

#include <matrix/math.hpp>

#include <lib/algorithm/DepthMRAC.hpp>
#include <lib/algorithm/AllocationResidual.hpp>
#include <lib/algorithm/first_derivative.hpp>
#include <lib/algorithm/SpeedMRAC.hpp>

using namespace time_literals;

class HydroPositionControl final : public ModuleBase<HydroPositionControl>,
	public ModuleParams,
	public px4::WorkItem
{
public:
	HydroPositionControl();
	~HydroPositionControl() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init();

private:
	void Run() override;

	// 将参数系统中的值缓存为 MRAC/限幅等所需的成员变量
	void _update_cached_params_from_param_system();

	// 首次进入时也需要初始化一次缓存（否则上电后不动参数会保持默认0）
	void _ensure_cached_params_initialized();

	// 调度触发：本模块直接使用 debug_vect 里的视觉/动捕位置。
	uORB::SubscriptionCallbackWorkItem _debug_vect_sub{this, ORB_ID(debug_vect)};

	// 任务1：读取遥控器输入
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};

	// 额外传感：姿态、角速度
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)};

	// 飞行状态（用于模式切换）
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	// 最新控制分配结果（用于残差计算）
	uORB::Subscription _hydro_allocate_message_sub{ORB_ID(hydro_allocate_message)};

	// 参数更新
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// 任务1：发布姿态目标值
	uORB::Publication<vehicle_attitude_setpoint_s> _attitude_sp_pub{ORB_ID(vehicle_attitude_setpoint)};

	// 任务2/3：发布期望力（用于后续控制分配）
	uORB::Publication<vehicle_thrust_setpoint_s> _hydro_thrust_sp_pub{ORB_ID(hydro_thrust_setpoint)};
	// 手动模式：发布期望力矩（用于后续控制分配）
	uORB::Publication<vehicle_torque_setpoint_s> _hydro_torque_sp_pub{ORB_ID(hydro_torque_setpoint)};

	// 订阅缓存
	manual_control_setpoint_s _manual_control_setpoint{};
	vehicle_attitude_s _vehicle_attitude{};
	vehicle_angular_velocity_s _vehicle_angular_velocity{};
	debug_vect_s _debug_vect{};
	vehicle_status_s _vehicle_status{};
	hydro_allocate_message_s _hydro_allocate_message{};

	// 模式输出缓存
	vehicle_thrust_setpoint_s _hydro_thrust_setpoint{};
	vehicle_torque_setpoint_s _hydro_torque_setpoint{};

	// 估计/派生状态（自适应控制可能用到）
	float _u{NAN};       // body-x (FRD) forward speed
	float _w{NAN};       // body-z (FRD) down speed
	float _hdot{NAN};    // depth rate (depth positive down)
	float _h{NAN};       // depth estimate (positive down)
	float _q{NAN};       // body-y pitch rate (rad/s)
	float _pos_jump_gate{0.15f};

	// 控制器状态
	float _depth_i{0.f};
	float _speed_i{0.f};
	hrt_abstime _last_ctrl_ts{0};
	FIRST_DERIVATIVE _debug_x_deriv{};
	FIRST_DERIVATIVE _debug_y_deriv{};
	FIRST_DERIVATIVE _debug_z_deriv{};
	static constexpr uint8_t DEBUG_POSITION_DERIVATIVE_WINDOW{10};

	perf_counter_t _loop_perf{nullptr};

	// MRAC controllers (library)
	DepthMRAC _depth_mrac{};
	SpeedMRAC _speed_mrac{};
	AllocationResidual _allocation_residual{};

	// Cached MRAC parameters (updated from param system in this module)
	MAVParams _mav_params{};
	DepthAdpParams _depth_adp_params{};
	AdpParams _speed_adp_params{};
	float _fz_min{-50.f};
	float _fz_max{50.f};
	float _fx_min{-50.f};
	float _fx_max{50.f};

	float _last_fx_sp{0.f};
	float _last_fz_sp{0.f};
	float _delta_fx_pch{0.f};
	float _delta_fz_pch{0.f};

	MAVResidualModelParams _mav_residual_model_params{};
	AllocationResidualParams _allocation_residual_params{};

	// MANUAL mode output limits (N / N*m)
	//	语义：在 NAVIGATION_STATE_MANUAL 下，遥控器的 [-1..1] 输入会被映射为“非归一化”的力/力矩命令，
	//	并在本模块内按这些上下限做硬限幅，然后发布到：
	//	- hydro_thrust_setpoint.xyz[]  (单位：N)
	//	- hydro_torque_setpoint.xyz[]  (单位：N·m)
	//	这些上下限来自参数：HY_F{X,Z}_MAN_{MIN,MAX} 与 HY_T{X,Y,Z}_MAN_{MIN,MAX}。
	//	注意：这里的 x/y/z 轴均使用机体系 FRD（x前、y右、z下）。
	float _fz_man_min{-50.f};
	float _fz_man_max{50.f};
	float _fx_man_min{-50.f};
	float _fx_man_max{50.f};

	// MANUAL torque limits (N·m)
	//	_tx/_ty/_tz 分别是绕机体系 x/y/z 轴的力矩限幅，对应 roll/pitch/yaw 通道最终输出的扭矩命令。
	//	例如：_tz_man_max 限制手动 yaw 杆输出的最大偏航力矩。
	float _tx_man_min{-10.f};
	float _tx_man_max{10.f};
	float _ty_man_min{-10.f};
	float _ty_man_max{10.f};
	float _tz_man_min{-10.f};
	float _tz_man_max{10.f};

	// STAB yaw rate limit (rad/s)
	float _yaw_rate_max{1.0f};

	// STAB模式：速度/俯仰PI积分
	float _speed_i_pi{0.f};
	float _pitch_i_pi{0.f};

	DEFINE_PARAMETERS(
		// 深度目标(QGC)
		(ParamFloat<px4::params::HY_DEPTH_SP>) _param_hy_depth_sp,
		(ParamFloat<px4::params::HY_POS_JMP_GATE>) _param_hy_pos_jmp_gate,

		// STAB yaw rate limit
		(ParamFloat<px4::params::HY_YAW_R_MAX>) _param_hy_yaw_r_max,

		// MANUAL force/torque limits
		(ParamFloat<px4::params::HY_FX_MAN_MIN>) _param_hy_fx_man_min,
		(ParamFloat<px4::params::HY_FX_MAN_MAX>) _param_hy_fx_man_max,
		(ParamFloat<px4::params::HY_FZ_MAN_MIN>) _param_hy_fz_man_min,
		(ParamFloat<px4::params::HY_FZ_MAN_MAX>) _param_hy_fz_man_max,
		(ParamFloat<px4::params::HY_TX_MAN_MIN>) _param_hy_tx_man_min,
		(ParamFloat<px4::params::HY_TX_MAN_MAX>) _param_hy_tx_man_max,
		(ParamFloat<px4::params::HY_TY_MAN_MIN>) _param_hy_ty_man_min,
		(ParamFloat<px4::params::HY_TY_MAN_MAX>) _param_hy_ty_man_max,
		(ParamFloat<px4::params::HY_TZ_MAN_MIN>) _param_hy_tz_man_min,
		(ParamFloat<px4::params::HY_TZ_MAN_MAX>) _param_hy_tz_man_max,

		// ========= MRAC: MAV params =========
		(ParamFloat<px4::params::HY_MASS>) _param_hy_mass,
		(ParamFloat<px4::params::HY_G_BAR>) _param_hy_g_bar,
		(ParamFloat<px4::params::HY_T_MAX>) _param_hy_t_max,

		// ========= MRAC: depth adaptive params =========
		(ParamFloat<px4::params::HY_D_OMEGA>) _param_hy_d_omega,
		(ParamFloat<px4::params::HY_D_ZETA>) _param_hy_d_zeta,
		(ParamFloat<px4::params::HY_D_LMIN>) _param_hy_d_lmin,
		(ParamFloat<px4::params::HY_D_TMAX>) _param_hy_d_tmax,
		(ParamFloat<px4::params::HY_D_G0>) _param_hy_d_g0,
		(ParamFloat<px4::params::HY_D_G1>) _param_hy_d_g1,
		(ParamFloat<px4::params::HY_D_G2>) _param_hy_d_g2,
		(ParamFloat<px4::params::HY_D_G3>) _param_hy_d_g3,
		(ParamFloat<px4::params::HY_D_G4>) _param_hy_d_g4,
		(ParamFloat<px4::params::HY_D_G5>) _param_hy_d_g5,

		// ========= MRAC: speed adaptive params =========
		(ParamFloat<px4::params::HY_V_LAMBDA>) _param_hy_v_lambda,
		(ParamFloat<px4::params::HY_V_LMIN>) _param_hy_v_lmin,
		(ParamFloat<px4::params::HY_V_TMAX>) _param_hy_v_tmax,
		(ParamFloat<px4::params::HY_V_G0>) _param_hy_v_g0,
		(ParamFloat<px4::params::HY_V_G1>) _param_hy_v_g1,
		(ParamFloat<px4::params::HY_V_G2>) _param_hy_v_g2,
		(ParamFloat<px4::params::HY_V_G3>) _param_hy_v_g3,
		(ParamFloat<px4::params::HY_V_G4>) _param_hy_v_g4,
		(ParamFloat<px4::params::HY_V_G5>) _param_hy_v_g5,

		// ========= MRAC: output limits =========
		(ParamFloat<px4::params::HY_FZ_MIN>) _param_hy_fz_min,
		(ParamFloat<px4::params::HY_FZ_MAX>) _param_hy_fz_max,
		(ParamFloat<px4::params::HY_FX_MIN>) _param_hy_fx_min,
		(ParamFloat<px4::params::HY_FX_MAX>) _param_hy_fx_max
	)
};

#endif // HYDROPOSITIONCONTROL_HPP_
