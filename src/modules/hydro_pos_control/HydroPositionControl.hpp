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
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>

#include <uORB/topics/debug_array.h>
#include <uORB/topics/debug_value.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_acceleration.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/hydro_allocate_message.h>

#include <matrix/math.hpp>

#include <lib/algorithm/DepthMRAC.hpp>
#include <lib/algorithm/AllocationResidual.hpp>
#include <lib/algorithm/velocityCalc.hpp>
#include <lib/algorithm/SpeedMRAC.hpp>

using namespace time_literals;

class HydroPositionControl final : public ModuleBase<HydroPositionControl>,
	public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	/**
	 * @brief 构造 hydro_pos_control 模块对象。
	 *
	 * @usage 由 `task_spawn()` 创建；对象创建后需要调用 `init()` 注册调度回调。
	 */
	HydroPositionControl();

	/**
	 * @brief 析构模块对象并释放内部资源。
	 *
	 * @usage 模块退出或初始化失败时由框架/清理路径调用。
	 */
	~HydroPositionControl() override;

	/**
	 * @brief PX4 模块启动入口。
	 *
	 * @param argc CLI 参数数量。
	 * @param argv CLI 参数数组。
	 * @return PX4_OK 表示启动成功；PX4_ERROR 表示启动失败。
	 */
	static int task_spawn(int argc, char *argv[]);

	/**
	 * @brief 处理自定义 CLI 命令。
	 *
	 * @param argc CLI 参数数量。
	 * @param argv CLI 参数数组。
	 * @return 命令处理结果；当前无自定义命令时返回 usage 结果。
	 */
	static int custom_command(int argc, char *argv[]);

	/**
	 * @brief 打印模块使用说明。
	 *
	 * @param reason 可选错误原因。
	 * @return 0 表示 usage 打印完成。
	 */
	static int print_usage(const char *reason = nullptr);

	/**
	 * @brief 初始化订阅和工作队列触发源。
	 *
	 * @return true 表示初始化成功；false 表示回调注册失败。
	 */
	bool init();

private:
	/**
	 * @brief 模块主循环，由 vehicle_mocap_odometry 回调调度。
	 *
	 * @usage 内部完成参数更新、速度估计、姿态目标和期望力 setpoint 发布。
	 */
	void Run() override;

	/**
	 * @brief 将参数系统中的值缓存为 MRAC、限幅和速度估计所需的成员变量。
	 *
	 * @usage 参数更新或首次运行时调用，避免 Run() 中反复直接读取参数系统。
	 */
	void _update_cached_params_from_param_system();

	/**
	 * @brief 确保参数缓存已经初始化。
	 *
	 * @usage 首次进入 Run() 时兜底调用，防止上电后未触发 parameter_update 导致缓存保持默认值。
	 */
	void _ensure_cached_params_initialized();

	/**
	 * @brief 重置深度/速度自适应控制器的内部自适应状态。
	 *
	 * @usage 每次从非自稳模式切换到自稳模式时调用，确保 MRAC 参数从当前状态重新初始化。
	 */
	void _reset_adaptive_controllers();

	// 调度触发：本模块直接使用 vehicle_mocap_odometry 里的视觉/动捕位置。
	uORB::SubscriptionCallbackWorkItem _mocap_odometry_sub{this, ORB_ID(vehicle_mocap_odometry)};

	// 任务1：读取遥控器输入
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};

	// 额外传感：姿态、加速度、角速度
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};               ///< 机体姿态 q_nb，用于速度从世界系转 body FRD
	uORB::Subscription _vehicle_acceleration_sub{ORB_ID(vehicle_acceleration)};       ///< body FRD 加速度，Kalman 预测输入，包含重力
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)}; ///< body FRD 角速度，取 pitch rate 给控制器
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};                  ///< 当前导航状态，用于只在自稳模式运行位置控制器

	// 最新控制分配结果（用于残差计算）
	uORB::Subscription _hydro_allocate_message_sub{ORB_ID(hydro_allocate_message)};

	// 参数更新
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// 任务1：发布水下姿态目标值
	uORB::Publication<vehicle_attitude_setpoint_s> _attitude_sp_pub{ORB_ID(hydro_attitude_setpoint)};

	// 任务2/3：发布期望力（用于后续控制分配）
	uORB::Publication<vehicle_thrust_setpoint_s> _hydro_thrust_sp_pub{ORB_ID(hydro_thrust_setpoint)};
	uORB::Publication<debug_array_s> _velocity_debug_array_pub{ORB_ID(debug_array)}; ///< 发布两种速度算法结果，供 PlotJuggler 对比

	// 订阅缓存
	manual_control_setpoint_s _manual_control_setpoint{};       ///< 遥控器输入缓存
	vehicle_attitude_s _vehicle_attitude{};                     ///< 姿态消息缓存，四元数表示 body 到世界系
	vehicle_angular_velocity_s _vehicle_angular_velocity{};     ///< 角速度消息缓存，单位 rad/s
	vehicle_odometry_s _mocap_odometry{};                       ///< 外部视觉/动捕里程计输入缓存，position 单位 m
	vehicle_acceleration_s _vehicle_acceleration{};             ///< 加速度消息缓存，body FRD，单位 m/s^2
	vehicle_status_s _vehicle_status{};                         ///< 车辆模式状态缓存
	hydro_allocate_message_s _hydro_allocate_message{};         ///< 控制分配结果缓存，用于残差估计

	// 估计/派生状态（自适应控制可能用到）
	float _u{NAN};       // body-x (FRD) forward speed
	float _w{NAN};       // body-z (FRD) down speed
	float _hdot{NAN};    // depth rate (depth positive down)
	float _h{NAN};       // depth estimate (positive down)
	float _q{NAN};       // body-y pitch rate (rad/s)
	float _pos_jump_gate{0.15f};                         ///< 动捕位置跳变剔除门限，单位 m
	VelocityCalc::Params _velocity_calc_params{};        ///< 从 QGC 参数缓存后的速度估计器参数

	// 控制器状态
	float _depth_i{0.f};
	float _speed_i{0.f};
	hrt_abstime _last_ctrl_ts{0};                        ///< 上一次控制循环时间戳，单位 us
	hrt_abstime _last_velocity_debug_pub{0};             ///< 上一次 debug_array 速度对比发布时间戳，单位 us
	VelocityCalc _velocity_calc_sliding{};               ///< 始终运行的滑动窗口速度估计器
	VelocityCalc _velocity_calc_kalman{};                ///< 始终运行的 Kalman 速度估计器
	bool _was_in_stab{false};                            ///< 上一轮是否处于自稳模式，用于检测切入边沿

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

	float _manual_pitch_max{0.0f}; ///< pitch 杆映射到 pitch_body 的最大角度，单位 rad。
	float _manual_roll_max{0.0f};  ///< roll 杆映射到 roll_body 的最大角度，单位 rad。

	DEFINE_PARAMETERS(
		// 深度目标(QGC)
		(ParamFloat<px4::params::HY_DEPTH_SP>) _param_hy_depth_sp,
		(ParamFloat<px4::params::HY_POS_JMP_GATE>) _param_hy_pos_jmp_gate,
		(ParamInt<px4::params::HY_VEL_METHOD>) _param_hy_vel_method,
		(ParamInt<px4::params::HY_VEL_WIN>) _param_hy_vel_win,
		(ParamFloat<px4::params::HY_KF_SIG_ACC>) _param_hy_kf_sig_acc,
		(ParamFloat<px4::params::HY_KF_SIG_BIAS>) _param_hy_kf_sig_bias,
		(ParamFloat<px4::params::HY_KF_SIG_LEV>) _param_hy_kf_sig_lev,
		(ParamFloat<px4::params::HY_KF_SIG_POS>) _param_hy_kf_sig_pos,
		(ParamFloat<px4::params::HY_KF_INIT_V>) _param_hy_kf_init_v,
		(ParamFloat<px4::params::HY_KF_INIT_B>) _param_hy_kf_init_b,
		(ParamFloat<px4::params::HY_KF_INIT_L>) _param_hy_kf_init_l,
		(ParamFloat<px4::params::HY_KF_MAX_DT>) _param_hy_kf_max_dt,
		(ParamFloat<px4::params::HY_KF_GATE>) _param_hy_kf_gate,
		(ParamFloat<px4::params::HY_KF_GRAV_Z>) _param_hy_kf_grav_z,
		(ParamFloat<px4::params::HY_KF_LEV_X>) _param_hy_kf_lev_x,
		(ParamFloat<px4::params::HY_KF_LEV_Y>) _param_hy_kf_lev_y,
		(ParamFloat<px4::params::HY_KF_LEV_Z>) _param_hy_kf_lev_z,

		// Manual stick to attitude limits
		(ParamFloat<px4::params::HY_POS_P_MAX>) _param_hy_pos_p_max,
		(ParamFloat<px4::params::HY_POS_R_MAX>) _param_hy_pos_r_max,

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
