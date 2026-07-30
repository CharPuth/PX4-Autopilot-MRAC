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
#include <uORB/SubscriptionInterval.hpp>

#include <uORB/topics/battery_status.h>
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
#include <uORB/topics/hydro_allocation_residual.h>
#include <uORB/topics/hydro_velocity.h>

#include <matrix/math.hpp>

#include <lib/algorithm/DepthMRAC.hpp>
#include <lib/algorithm/velocityCalc.hpp>
#include <lib/algorithm/SpeedMRAC.hpp>
#include <lib/algorithm/SimplePID.hpp>
#include <lib/algorithm/timer.h>

using namespace time_literals;

class HydroPositionControl final : public ModuleBase<HydroPositionControl>,
	public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	/**
	 * @brief 构造 hydro_pos_control 模块对象。
	 *
	 * @usage 由 `task_spawn()` 创建；对象创建后需要调用 `init()` 启动固定周期调度。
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
	 * @brief 初始化订阅和固定周期工作队列调度。
	 *
	 * @return true 表示初始化成功。
	 */
	bool init();

private:
	/**
	 * @brief 模块主循环，由 WorkQueue 按固定周期调度。
	 *
	 * @usage 内部完成参数更新、速度估计、姿态目标和期望力 setpoint 发布。
	 */
	void Run() override;

	/**
	 * @brief 将参数系统中的值缓存为 PID/MRAC、限幅和速度估计所需的成员变量。
	 *
	 * @usage 参数更新或首次运行时调用，避免 Run() 中反复直接读取参数系统。
	 */
	void _update_cached_params_from_param_system();

	/**
	 * @brief 清除速度 PID 和深度串级 PID 状态，并标记 MRAC 需在下一个有效控制周期重置。
	 * @param 无。
	 * @return 无。
	 * @usage 离开 STAB、状态无效或 PID/MRAC 选择发生变化时调用。
	 */
	void reset_controllers();

	// 动捕位置输入：周期 Run() 中发现更新时刷新动捕 watchdog 并进入速度/深度控制器。
	uORB::Subscription _mocap_odometry_sub{ORB_ID(vehicle_mocap_odometry)};

	// 遥控器输入：周期 Run() 中轮询，未更新时沿用上一帧缓存。
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	// 电池状态：读取电压补偿比例，只用于缩放最终发布的物理期望力。
	uORB::Subscription _battery_status_sub{ORB_ID(battery_status)};

	// 额外传感：姿态、加速度、角速度
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};               ///< 机体姿态 q_nb，用于速度从世界系转 body FRD
	uORB::Subscription _vehicle_acceleration_sub{ORB_ID(vehicle_acceleration)};       ///< body FRD 加速度，Kalman 预测输入，包含重力
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)}; ///< body FRD 角速度，取 pitch rate 给控制器
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};                  ///< 当前导航状态，用于只在自稳模式运行位置控制器

	// 最新分配残差信号（用于PCH/MRAC残差反馈）
	uORB::Subscription _hydro_allocation_residual_sub{ORB_ID(hydro_allocation_residual)};

	// 参数更新
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// 任务1：发布水下姿态目标值
	uORB::Publication<vehicle_attitude_setpoint_s> _attitude_sp_pub{ORB_ID(hydro_attitude_setpoint)};

	// 任务2/3：发布期望力（用于后续控制分配）
	uORB::Publication<vehicle_thrust_setpoint_s> _hydro_thrust_sp_pub{ORB_ID(hydro_thrust_setpoint)};
	uORB::Publication<hydro_velocity_s> _hydro_velocity_pub{ORB_ID(hydro_velocity)}; ///< 发布 hydro 速度估计，供分配器计算水翼动压
	uORB::Publication<debug_array_s> _velocity_debug_array_pub{ORB_ID(debug_array)}; ///< 发布两种速度算法结果，供 PlotJuggler 对比

	// 订阅缓存
	manual_control_setpoint_s _manual_control_setpoint{};       ///< 遥控器输入缓存
	vehicle_attitude_s _vehicle_attitude{};                     ///< 姿态消息缓存，四元数表示 body 到世界系
	vehicle_angular_velocity_s _vehicle_angular_velocity{};     ///< 角速度消息缓存，单位 rad/s
	vehicle_odometry_s _mocap_odometry{};                       ///< 外部视觉/动捕里程计输入缓存，position 单位 m
	vehicle_acceleration_s _vehicle_acceleration{};             ///< 加速度消息缓存，body FRD，单位 m/s^2
	vehicle_status_s _vehicle_status{};                         ///< 车辆模式状态缓存
	hydro_allocation_residual_s _hydro_allocation_residual{};   ///< 控制分配残差缓存，符号约定由allocator发布端定义
	matrix::Vector3f _mocap_imu_position_ned{NAN, NAN, NAN};     ///< 坐标旋转和杆臂补偿后的 IMU 原点 NED 位置，单位 m

	// 估计/派生状态（自适应控制可能用到）
	float _u{NAN};       // body-x (FRD) forward speed
	float _w{NAN};       // body-z (FRD) down speed
	float _hdot{NAN};    // depth rate (depth positive down)
	float _h{NAN};       // depth estimate (positive down)
	float _q{NAN};       // body-y pitch rate (rad/s)

	VelocityCalc::Method _velocity_method{VelocityCalc::Method::SlidingWindow}; ///< 速度估计方法：0=滑窗，1=Kalman
	VelocityCalc _velocity_calc_sliding{};               ///< 始终运行的滑动窗口速度估计器
	VelocityCalc _velocity_calc_kalman{};                ///< 始终运行的 Kalman 速度估计器
	VelocityCalc::Params _velocity_calc_params{};        ///< 从 QGC 参数缓存后的速度估计器参数
	bool _sliding_ready{false}; // 滑动窗口是否开始输出有效数据。

	// 控制器状态
	hrt_abstime _last_velocity_debug_pub{0};             ///< 上一次 debug_array 速度对比发布时间戳，单位 us
	int32_t _debug_array_type{0}; ///< QGC 参数选择的 debug_array 数据类型：0=velocity，1=control，2=residual。

	DEV_TIMER_t _mocap_update_timer{};                   ///< 动捕更新 watchdog；收到新 vehicle_mocap_odometry 时重启。

	perf_counter_t _loop_perf{nullptr};

	// STAB force controllers (library)
	DepthMRAC _depth_mrac{};
	SpeedMRAC _speed_mrac{};
	SimplePID _depth_position_pid{}; ///< 深度串级外环 PID：深度误差转换为垂向速度目标，向下为正。
	SimplePID _depth_velocity_pid{}; ///< 深度串级内环 PID：垂向速度误差转换为机体 z 向期望力 Fz。
	SimplePID _speed_pid{}; ///< 合速度通道 PID，输出为机体 x 向期望力 Fx。
	SimplePIDParams _depth_position_pid_params{}; ///< QGC 配置的深度外环 PID 参数和垂向速度目标限制。
	SimplePIDParams _depth_velocity_pid_params{}; ///< QGC 配置的深度速度内环 PID 参数和 Fz 限制。
	SimplePIDParams _speed_pid_params{}; ///< QGC 配置的合速度 PID 参数和 Fx 限制。

	bool _is_pid_need_reset{false}; ///< 下一个有效 STAB 周期是否需要重置PID控制器。
	bool _is_mrac_need_reset{false}; ///< 下一个有效 STAB 周期是否需要重置MRAC控制器。
	int32_t _control_method{0}; ///< STAB 控制器选择：0=PID，1=MRAC。

	// Cached PID/MRAC parameters (updated from param system in this module)
	float _m{2.977f}; ///< 潜航器等效质量，单位 kg，由 HY_MASS 参数缓存。
	float _G_bar{0.f}; ///< 净重力/配平重量，单位 N，由 HY_G_BAR 参数缓存。
	DepthAdpParams _depth_adp_params{};
	AdpParams _speed_adp_params{};

	float _fz_min{-50.f};
	float _fz_max{50.f};
	float _min_thrust{-5.f}; ///< 速度通道 Fx 输出下限，单位 N；由 HY_MIN_THRUST 配置。
	float _max_thrust{26.f}; ///< 单个水下推进器最大推力，单位 N；用于 Fx 上限和手动推力映射。

	float _fx_sp{0.f};    // 控制器输出
	float _fz_sp{0.f};    // 控制器输出
	float _delta_fx{0.f};  // 残差
	float _delta_fz{0.f};

	/**
	 * @brief 对控制分配输出的原始残差做 PCH 前处理。
	 *
	 * @usage Run() 中分别处理 Fx/Fz 残差；输入残差符号约定为 command - actual。
	 * @return 经过死区和限幅后的残差。
	 */
	float process_allocation_residual(float residual, float target, float deadzone, float residual_max);

	float _manual_pitch_max{0.0f}; ///< pitch 杆映射到 pitch_body 的最大角度，单位 rad。
	float _pitch_setpoint{0.0f}; ///< pitch 目标值，来自 HY_P_SP，参数单位 deg、缓存单位 rad。
	float _manual_roll_max{0.0f};  ///< roll 杆映射到 roll_body 的最大角度，单位 rad。
	float _manual_thrust_fx_thr{0.5f}; ///< 油门杆映射到手动 Fx 指令时的归一化上限，范围 0..1。
	float _manual_thrust_fz_thr{0.5f}; ///< pitch 杆映射到手动 Fz 指令时的归一化绝对值上限，范围 0..1。
	float _battery_scale{1.0f}; ///< 最近一次有效的 battery_status.scale，仅用于期望力电压补偿。

	DEFINE_PARAMETERS(
		// 电池电压补偿开关；只影响 hydro_thrust_setpoint，不影响姿态目标。
		(ParamBool<px4::params::HY_BAT_SCALE_EN>) _param_hy_bat_scale_en,

		// 深度目标(QGC)
		(ParamFloat<px4::params::HY_DEPTH_SP>) _param_hy_depth_sp,
		(ParamFloat<px4::params::HY_SPEED_SP>) _param_hy_speed_sp, ///< QGC 配置的合速度目标，单位 m/s。
		(ParamFloat<px4::params::HY_ALT_SPEED>)_param_hy_alt_speed, ///< 备用速度，单位 m/s。
		(ParamInt<px4::params::HY_VEL_METHOD>) _param_hy_vel_method,
		(ParamInt<px4::params::HY_CTRL_METHOD>) _param_hy_ctrl_method,
		(ParamInt<px4::params::HY_DBG_TYPE>) _param_hy_dbg_type,

		// ========= PID: longitudinal speed loop =========
		(ParamFloat<px4::params::HY_V_PID_P>) _param_hy_v_pid_p,
		(ParamFloat<px4::params::HY_V_PID_I>) _param_hy_v_pid_i,
		(ParamFloat<px4::params::HY_V_PID_D>) _param_hy_v_pid_d,
		(ParamFloat<px4::params::HY_V_PID_FF>) _param_hy_v_pid_ff,
		(ParamFloat<px4::params::HY_V_PID_IMAX>) _param_hy_v_pid_imax,
		(ParamFloat<px4::params::HY_V_PID_DB>) _param_hy_v_pid_db,

		// ========= PID: depth-position outer loop =========
		(ParamFloat<px4::params::HY_DP_PID_P>) _param_hy_dp_pid_p,
		(ParamFloat<px4::params::HY_DP_PID_I>) _param_hy_dp_pid_i,
		(ParamFloat<px4::params::HY_DP_PID_D>) _param_hy_dp_pid_d,
		(ParamFloat<px4::params::HY_DP_PID_IMAX>) _param_hy_dp_pid_imax,
		(ParamFloat<px4::params::HY_DP_PID_DB>) _param_hy_dp_pid_db,
		(ParamFloat<px4::params::HY_DP_VEL_LIM>) _param_hy_dp_vel_lim,

		// ========= PID: depth-velocity inner loop =========
		(ParamFloat<px4::params::HY_DV_PID_P>) _param_hy_dv_pid_p,
		(ParamFloat<px4::params::HY_DV_PID_I>) _param_hy_dv_pid_i,
		(ParamFloat<px4::params::HY_DV_PID_D>) _param_hy_dv_pid_d,
		(ParamFloat<px4::params::HY_DV_PID_FF>) _param_hy_dv_pid_ff,
		(ParamFloat<px4::params::HY_DV_PID_IMAX>) _param_hy_dv_pid_imax,
		(ParamFloat<px4::params::HY_DV_PID_DB>) _param_hy_dv_pid_db,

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

		(ParamInt<px4::params::HY_VEL_WIN>) _param_hy_vel_win,
		(ParamFloat<px4::params::HY_POS_JMP_GATE>) _param_hy_pos_jmp_gate,

		// Manual stick to attitude limits
		(ParamFloat<px4::params::HY_POS_P_MAX>) _param_hy_pos_p_max,
		(ParamFloat<px4::params::HY_POS_R_MAX>) _param_hy_pos_r_max,
		(ParamFloat<px4::params::HY_MAN_FX_THR>) _param_hy_man_fx_thr,
		(ParamFloat<px4::params::HY_MAN_FZ_THR>) _param_hy_man_fz_thr,

		// ========= Shared physical/model parameters =========
		(ParamFloat<px4::params::HY_MASS>) _param_hy_mass,
		(ParamFloat<px4::params::HY_G_BAR>) _param_hy_g_bar,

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
		(ParamFloat<px4::params::HY_MIN_THRUST>) _param_hy_min_thrust,
		(ParamFloat<px4::params::HY_MAX_THRUST>) _param_hy_max_thrust,

		(ParamFloat<px4::params::HY_P_SP>) _param_hy_p_sp, ///< QGC 配置的 pitch 目标值，单位 deg。
		(ParamInt<px4::params::HY_P_SRC>) _param_hy_p_src,

		(ParamInt<px4::params::HY_RES_DISABLE>) _param_hy_res_disable
	)
};

#endif // HYDROPOSITIONCONTROL_HPP_
