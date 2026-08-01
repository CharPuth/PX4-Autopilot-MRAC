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

#include "HydroPositionControl.hpp"

#include <px4_platform_common/events.h>

#include <lib/mathlib/mathlib.h>

using math::radians;

// hydro_pos_control 固定运行周期，100 Hz。
// 这个值千万不能给太高，因为它决定了后面的allocator模块的运行频率。
// 对于有些舵机只允许50Hz的运行频率
static constexpr uint32_t CONTROL_RUN_INTERVAL_US{10000};
static constexpr hrt_abstime RESIDUAL_TIMEOUT_US{100000}; // allocator residual 最大有效年龄，100 ms。
static constexpr float MOCAP_UPDATE_TIMEOUT_S{0.5f}; // vehicle_mocap_odometry 最大允许断更时间，单位 s。
static constexpr hrt_abstime DEBUG_ARRAY_INTERVAL_US{500000}; // debug_array发布间隔，2Hz
static constexpr int32_t DEBUG_ARRAY_TYPE_VELOCITY{0}; // debug_array 类型：速度估计对比。
static constexpr int32_t DEBUG_ARRAY_TYPE_CONTROL{1}; // debug_array 类型：控制状态和力输出。
static constexpr int32_t DEBUG_ARRAY_TYPE_RESIDUAL{2}; // debug_array 类型：分配残差输入和处理结果。
static constexpr int32_t CONTROL_METHOD_PID{0}; // HY_CTRL_METHOD=0：STAB 使用 SimplePID。
static constexpr int32_t CONTROL_METHOD_MRAC{1}; // HY_CTRL_METHOD=1：STAB 使用 MRAC。

/**
 * @brief 构造 hydro_pos_control 模块实例。
 *
 * @param 无显式参数；通过 PX4 ModuleParams 和 ScheduledWorkItem 基类完成参数和工作队列初始化。
 *
 * @usage 仅由 `task_spawn()` 创建模块对象时调用；工作队列使用 nav_and_controllers。
 */
HydroPositionControl::HydroPositionControl() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME ": cycle"))
{
}

/**
 * @brief 析构 hydro_pos_control 模块实例。
 *
 * @param 无。
 *
 * @usage 模块退出或初始化失败清理时调用，负责释放性能计数器。
 */
HydroPositionControl::~HydroPositionControl()
{
	perf_free(_loop_perf);
}

/**
 * @brief 初始化模块订阅和固定周期调度。
 *
 * @param 无。
 * @return true 表示模块已进入周期调度。
 *
 * @usage `task_spawn()` 创建对象后立即调用；成功后由 WorkQueue 按固定周期触发 Run()。
 */
bool HydroPositionControl::init()
{
	updateParams();
	_update_cached_params_from_param_system();

	// 初始化动捕 watchdog。若启动后一直没有 vehicle_mocap_odometry 更新，周期 Run() 会在超时后保持安全输出。
	DEV_TIMER_StartTimer(&_mocap_update_timer, MOCAP_UPDATE_TIMEOUT_S);
	ScheduleOnInterval(CONTROL_RUN_INTERVAL_US);

	return true;
}

/**
 * @brief 对有限输入做限幅，对 NaN/Inf 输入返回 0。
 *
 * @param v 待限幅的输入值。
 * @param min_v 输出下限。
 * @param max_v 输出上限。
 * @return 若 `v` 有限则返回限幅后的值，否则返回 0。
 *
 * @usage 将遥控器输入映射为 roll/pitch 期望角时使用，避免非法值发布出去。
 */
static float constrain_finite(float v, float min_v, float max_v)
{
	if (!PX4_ISFINITE(v)) {
		return 0.f;
	}

	return math::constrain(v, min_v, max_v);
}

/**
 * @brief 功能：把当前 MAVROS/PX4 接收到的错位动捕位置旋转到真正的 NED 世界系。
 *
 * @param position_received 输入参数：PX4 当前 vehicle_mocap_odometry.position，单位 m。
 * @return 输出参数：NED 世界系刚体原点位置，顺序为 North/East/Down，单位 m。
 *
 * @usage 用法：每次收到或读取动捕位置时先调用一次，后续 Kalman、滑窗和深度通道只能使用转换后的坐标。
 *
 * 坐标关系来自 Doc/坐标系对齐.pdf：
 * 1. Motive 原始世界系为 X/Z 水平、Y 竖直；
 * 2. MAVROS 已按标准 ENU->NED 做了 [y_m, x_m, -z_m] 变换；
 * 3. 机器人实际需要的 NED 为 [z_m, -x_m, -y_m]。
 * 消去 Motive 原始分量后得到：
 *   p_ned = [-p_received.z, -p_received.y, -p_received.x]。
 */
static matrix::Vector3f transform_received_mocap_position_to_ned(const matrix::Vector3f &position_received)
{
	return matrix::Vector3f(-position_received(2), -position_received(1), -position_received(0));
}

/**
 * @brief 功能：用机体姿态和杆臂把动捕刚体原点位置换算为 IMU 原点位置。
 *
 * @param rigid_position_ned 输入参数：动捕刚体原点 R 在 NED 世界系中的位置 p_WR，单位 m。
 * @param q_nb 输入参数：Body FRD 到 NED 世界系的姿态四元数。
 * @param lever_arm_RI_B 输入参数：从刚体原点 R 指向 IMU 原点 I、表达在 Body FRD 的杆臂 r_RI_B，单位 m。
 * @return 输出参数：IMU 原点 I 在 NED 世界系中的位置 p_WI，单位 m。
 *
 * @usage 用法：新动捕样本到达且 vehicle_attitude 有效时调用；结果供滑窗速度和深度控制使用。
 *
 * PDF 中 Motive 刚体轴由 Marker 布局决定，不等于 Body FRD。杆臂因此必须表达在 Body FRD，
 * 并使用 p_WI = p_WR + R_NB * r_RI_B，不能使用 Motive 软件生成的任意刚体轴。
 */
static matrix::Vector3f rigid_origin_to_imu_origin_ned(const matrix::Vector3f &rigid_position_ned,
		const matrix::Quatf &q_nb, const matrix::Vector3f &lever_arm_RI_B)
{
	matrix::Quatf q_nb_normalized =
		q_nb; // 归一化后的 Body FRD -> NED 姿态，避免四元数数值漂移影响杆臂旋转。
	q_nb_normalized.normalize();
	const matrix::Dcmf R_nb(q_nb_normalized); // Body FRD 向量旋转到 NED 世界系的方向余弦矩阵。
	return rigid_position_ned + R_nb * lever_arm_RI_B;
}

/**
 * @brief 设置 debug_array 名称并补零。
 *
 * @param msg 输出参数，要发布的 debug_array 消息。
 * @param name 输入参数，目标名称字符串，长度超过 uORB 字段时截断。
 *
 * @usage 发布速度调试数组前调用，避免手写 name 字节导致未补零或越界。
 */
static void set_debug_array_name(debug_array_s &msg, const char *name)
{
	uint8_t i = 0;

	for (; i < sizeof(msg.name) && name[i] != '\0'; i++) {
		msg.name[i] = name[i];
	}

	for (; i < sizeof(msg.name); i++) {
		msg.name[i] = '\0';
	}
}

/**
 * @brief 功能：对分配器发布的原始 Fx/Fz 残差做 PCH 使用前处理。
 *
 * @param residual 输入参数，原始分配残差，符号为 command - actual。
 * @param target   输入参数，分配器期望力，用于判断残差的盈亏。
 * @param deadzone 输入参数，小残差死区；死区内输出 0，死区外扣除死区宽度。
 * @param residual_max 输入参数，残差绝对值限幅；小于等于 0 时不做限幅。
 * @return 处理后的残差，用于 MRAC 的 PCH 输入。
 *
 * @usage Run() 中分别处理 Fx/Fz 残差；本函数只做有限性检查、死区、限幅，不做滤波。
 */
float HydroPositionControl::process_allocation_residual(float residual, float target, float deadzone,
		float residual_max)
{
	if (!PX4_ISFINITE(residual) || !PX4_ISFINITE(target)) {
		return 0.f;
	}

	// residual = target - actual
	//
	// 判断“是否在目标方向上力不足”：
	//
	// target > 0 时：
	//   residual > 0 表示 actual < target，力不足。
	//
	// target < 0 时：
	//   residual < 0 表示 actual 比 target 更接近 0，负向力不足。
	//
	// 统一判断条件：
	//   target * residual > 0  表示力不足。
	if (fabsf(target) < 1e-6f) {
		// target接近0,默认实际力是过盈的，因此残差为0.
		return 0.f;

	}

	if (target * residual <= 0.f) {
		return 0.f;
	}

	const float dz = math::max(deadzone, 0.f);
	const float abs_residual = fabsf(residual);
	const float sign = (residual > 0.f) ? 1.f : ((residual < 0.f) ? -1.f : 0.f);
	const float gated = (abs_residual <= dz) ? 0.f : sign * (abs_residual - dz);
	//限幅：残差太大时，不让它直接全部进入 MRAC
	const float limited = (residual_max > 0.f) ? math::constrain(gated, -residual_max, residual_max) : gated;

	return limited;
}

/**
 * @brief 重置位置控制模块的 PID 状态，并延迟重置需要当前测量的 MRAC。
 *
 * @param 无。
 * @return 无。
 * @usage 离开 STAB、控制状态无效、动捕超时或 HY_CTRL_METHOD 切换时调用。
 */
void HydroPositionControl::reset_controllers()
{
	_depth_position_pid.reset();
	_depth_velocity_pid.reset();
	_speed_pid.reset();
}

/**
 * @brief 从 PX4 参数系统读取并缓存 hydro_pos_control 所需参数。
 *
 * @param 无；参数通过 DEFINE_PARAMETERS 生成的成员对象读取。
 *
 * @usage 参数更新消息到来或首次运行缓存未初始化时调用。PID/MRAC、限幅和速度估计参数都在这里同步。
 */
void HydroPositionControl::_update_cached_params_from_param_system()
{
	// 从 PX4 参数系统读取参数，并缓存到本模块成员变量。
	//
	// 目的：
	// - Run() 内部不直接堆叠大量 param.get()，保证主控制逻辑更清晰；
	// - 控制器算法库不直接读 PX4 参数：由模块层缓存并在 update() 时传入。
	//
	// 注意：这里更新的是“缓存”，并不做行为控制；控制逻辑仍在 Run() 里统一发布期望力和期望角度。
	_m = _param_hy_mass.get();
	_G_bar = _param_hy_g_bar.get();

	_depth_adp_params.omega = _param_hy_d_omega.get();
	_depth_adp_params.zeta = _param_hy_d_zeta.get();
	_depth_adp_params.h_Lambda_min = _param_hy_d_lmin.get();
	_depth_adp_params.h_Lambda_max = 10.0f;
	_depth_adp_params.h_Theta_max = _param_hy_d_tmax.get();
	_depth_adp_params.h_Lambda_dot_max = 1.0f;
	_depth_adp_params.h_Theta_dot_max = 1.0f;
	_depth_adp_params.h_err_deadzone = 0.01f;
	_depth_adp_params.h_residual_deadzone = 0.0f;
	_depth_adp_params.h_residual_max = 20.0f;
	_depth_adp_params.h_large_residual_threshold = 5.0f;
	_depth_adp_params.h_adaptive_enable = 1.0f;
	_depth_adp_params.freeze_adaptation_on_large_residual = 1.0f;
	_depth_adp_params.Gamma_diag(0) = _param_hy_d_g0.get();
	_depth_adp_params.Gamma_diag(1) = _param_hy_d_g1.get();
	_depth_adp_params.Gamma_diag(2) = _param_hy_d_g2.get();
	_depth_adp_params.Gamma_diag(3) = _param_hy_d_g3.get();
	_depth_adp_params.Gamma_diag(4) = _param_hy_d_g4.get();
	_depth_adp_params.Gamma_diag(5) = _param_hy_d_g5.get();

	_speed_adp_params.lambda = _param_hy_v_lambda.get();
	_speed_adp_params.v_Lambda_min = _param_hy_v_lmin.get();
	_speed_adp_params.v_Lambda_max = 10.0f;
	_speed_adp_params.v_Theta_max = _param_hy_v_tmax.get();
	_speed_adp_params.v_Lambda_dot_max = 1.0f;
	_speed_adp_params.v_Theta_dot_max = 1.0f;
	_speed_adp_params.v_err_deadzone = 0.01f;
	_speed_adp_params.v_residual_deadzone = 0.0f;
	_speed_adp_params.v_residual_max = 20.0f;
	_speed_adp_params.v_large_residual_threshold = 5.0f;
	_speed_adp_params.v_adaptive_enable = 1.0f;
	_speed_adp_params.freeze_adaptation_on_large_residual = 1.0f;
	_speed_adp_params.Gamma_diag(0) = _param_hy_v_g0.get();
	_speed_adp_params.Gamma_diag(1) = _param_hy_v_g1.get();
	_speed_adp_params.Gamma_diag(2) = _param_hy_v_g2.get();
	_speed_adp_params.Gamma_diag(3) = _param_hy_v_g3.get();
	_speed_adp_params.Gamma_diag(4) = _param_hy_v_g4.get();
	_speed_adp_params.Gamma_diag(5) = _param_hy_v_g5.get();

	_fz_min = _param_hy_fz_min.get();
	_fz_max = _param_hy_fz_max.get();
	_min_thrust = _param_hy_min_thrust.get();
	_max_thrust = _param_hy_max_thrust.get();

	// PID 增益只读取 QGC 参数，不再由 MRAC 的质量、自然频率、阻尼比或 lambda 推导。
	_speed_pid_params.kp = _param_hy_v_pid_p.get();
	_speed_pid_params.ki = _param_hy_v_pid_i.get();
	_speed_pid_params.kd = _param_hy_v_pid_d.get();
	_speed_pid_params.kff = _param_hy_v_pid_ff.get();
	_speed_pid_params.min_output = _min_thrust;
	_speed_pid_params.max_output = _max_thrust;
	_speed_pid_params.integral_limit = _param_hy_v_pid_imax.get();
	_speed_pid_params.deadband = _param_hy_v_pid_db.get();

	// 深度串级外环：输出为向下为正的垂向速度目标，而不是直接输出 Fz。
	_depth_position_pid_params.kp = _param_hy_dp_pid_p.get();
	_depth_position_pid_params.ki = _param_hy_dp_pid_i.get();
	_depth_position_pid_params.kd = _param_hy_dp_pid_d.get();
	// 当前只有恒定深度目标，没有独立的目标深度变化率，因此外环不使用前馈项。
	_depth_position_pid_params.kff = 0.f;
	// HY_DP_VEL_MAX 表示速度目标绝对值，外环输出按正负对称限幅。
	_depth_position_pid_params.min_output = -_param_hy_dp_vel_lim.get();
	_depth_position_pid_params.max_output = _param_hy_dp_vel_lim.get();
	_depth_position_pid_params.integral_limit = _param_hy_dp_pid_imax.get();
	_depth_position_pid_params.deadband = _param_hy_dp_pid_db.get();

	_depth_velocity_pid_params.kp = _param_hy_dv_pid_p.get();
	_depth_velocity_pid_params.ki = _param_hy_dv_pid_i.get();
	_depth_velocity_pid_params.kd = _param_hy_dv_pid_d.get();
	_depth_velocity_pid_params.kff = _param_hy_dv_pid_ff.get();

	_depth_velocity_pid_params.min_output = _fz_min;
	_depth_velocity_pid_params.max_output = _fz_max;
	_depth_velocity_pid_params.integral_limit = _param_hy_dv_pid_imax.get();
	_depth_velocity_pid_params.deadband = _param_hy_dv_pid_db.get();

	_control_method = math::constrain(_param_hy_ctrl_method.get(), CONTROL_METHOD_PID,
					  CONTROL_METHOD_MRAC);

	_velocity_method = (_param_hy_vel_method.get() == 1) ? VelocityCalc::Method::Kalman :
			   VelocityCalc::Method::SlidingWindow; // QGC 速度算法选择：0=滑窗，1=Kalman

	// 滑窗样本数，限制在 VelocityCalc 支持范围
	_velocity_calc_params.sliding_window = static_cast<uint8_t>(math::constrain(_param_hy_vel_win.get(), int32_t{2}, int32_t{100}));
	// 滑窗跳点剔除最小门限，单位 m
	_velocity_calc_params.outlier_min_gate = math::max(_param_hy_pos_jmp_gate.get(), 0.01f);
	_velocity_calc_params.kalman.sigma_acc = _param_hy_kf_sig_acc.get(); // Kalman 加速度噪声，单位 m/s^2
	_velocity_calc_params.kalman.sigma_acc_bias_rw = _param_hy_kf_sig_bias.get(); // Kalman 加速度零偏随机游走
	_velocity_calc_params.kalman.sigma_lever_rw =
		_param_hy_kf_sig_lev.get(); // Kalman 杆臂随机游走，单位 m/sqrt(s)
	_velocity_calc_params.kalman.sigma_mocap_pos = _param_hy_kf_sig_pos.get(); // Kalman 位置测量噪声，单位 m
	_velocity_calc_params.kalman.init_vel_std = _param_hy_kf_init_v.get(); // Kalman 初始速度标准差，单位 m/s
	_velocity_calc_params.kalman.init_bias_std = _param_hy_kf_init_b.get(); // Kalman 初始加速度零偏标准差
	_velocity_calc_params.kalman.init_lever_std = _param_hy_kf_init_l.get(); // Kalman 初始杆臂标准差，单位 m
	_velocity_calc_params.kalman.max_predict_dt = _param_hy_kf_max_dt.get(); // Kalman 单步预测最大 dt，单位 s
	_velocity_calc_params.kalman.mocap_gate_chi2 = _param_hy_kf_gate.get(); // Kalman 位置创新卡方门限
	_velocity_calc_params.kalman.gravity = matrix::Vector3f(0.f, 0.f, _param_hy_kf_grav_z.get()); // 世界系重力向量
	_velocity_calc_params.kalman.lever_arm_RI_R = matrix::Vector3f(_param_hy_kf_lev_x.get(), _param_hy_kf_lev_y.get(),
			_param_hy_kf_lev_z.get()); // r_RI_B：从动捕刚体原点 R 指向 IMU 原点 I，表达在 Body FRD，单位 m

	// 遥控杆到期望姿态角的映射幅值，参数单位为 deg，内部使用 rad。
	_manual_pitch_max = radians(_param_hy_pos_p_max.get());
	// HY_PSP_OFF 由 QGC 以 deg 配置；非法值回落为 0，内部统一缓存为 rad。
	_pitch_setpoint = PX4_ISFINITE(_param_hy_p_sp.get()) ? radians(_param_hy_p_sp.get()) : 0.f;
	_manual_roll_max = radians(_param_hy_pos_r_max.get());
	_manual_thrust_fx_thr = math::constrain(_param_hy_man_fx_thr.get(), 0.f, 1.f);
	_manual_thrust_fz_thr = math::constrain(_param_hy_man_fz_thr.get(), 0.f, 1.f);

	// QGC debug_array类型选择：0=velocity，1=control，2=residual。
	_debug_array_type = math::constrain(_param_hy_dbg_type.get(), DEBUG_ARRAY_TYPE_VELOCITY, DEBUG_ARRAY_TYPE_RESIDUAL);
}

/**
 * @brief hydro_pos_control 主循环。
 *
 * @param 无；由 PX4 WorkQueue 按 CONTROL_RUN_INTERVAL_US 固定周期调度。
 *
 * @usage 该函数完成传感器/参数更新、动捕位置到速度估计，以及期望角度/期望力输出发布。
 */
void HydroPositionControl::Run()
{
	if (should_exit()) {     // 检查是否要退出。如果系统要求这个模块停止工作，
		ScheduleClear(); // 停止周期调度，
		exit_and_cleanup();                   // 然后收尾退出。
		return;
	}

	perf_begin(_loop_perf);   // 开始给这次循环计时。

	// 本次控制循环时间戳（us）。用于 uORB 消息的 timestamp/timestamp_sample。
	const hrt_abstime now = hrt_absolute_time();
	hrt_abstime imu_sample_ts = now; // IMU 预测输入采样时间戳，默认当前时间兜底
	hrt_abstime mocap_sample_ts = now; // 动捕采样时间戳，收到新 vehicle_mocap_odometry 后覆盖。

	// 参数更新
	parameter_update_s param_update;

	if (_parameter_update_sub.update(&param_update)) {
		updateParams();   // 把 PX4 参数系统中的最新值同步到这些 _param_hy_xxx 对象中。
		_update_cached_params_from_param_system();
	}

	// battery_status.scale 是电压下降补偿比例。只缓存有限且为正的比例，并仅用于最终期望力发布。
	battery_status_s battery_status{};

	if (_battery_status_sub.update(&battery_status)) {
		if (_param_hy_bat_scale_en.get() && PX4_ISFINITE(battery_status.scale) && battery_status.scale > 0.f) {
			_battery_scale = battery_status.scale;

		} else {
			_battery_scale = 1.f;
		}

	} else if (!_param_hy_bat_scale_en.get()) {
		// 参数关闭后立即恢复不缩放，不依赖下一帧 battery_status 到来。
		_battery_scale = 1.f;
	}

	const bool is_mocap_updated = _mocap_odometry_sub.update(&_mocap_odometry); // 本次循环是否有新的动捕数据
	const bool is_imu_updated = _vehicle_acceleration_sub.update(
					    &_vehicle_acceleration);// 本轮是否有新IMU加速度样本
	const bool has_imu_accel = is_imu_updated
				   && PX4_ISFINITE(_vehicle_acceleration.xyz[0]) // IMU 加速度是否更新且有效
				   && PX4_ISFINITE(_vehicle_acceleration.xyz[1])
				   && PX4_ISFINITE(_vehicle_acceleration.xyz[2]);
	const bool has_new_mocap_position = is_mocap_updated
					    && PX4_ISFINITE(_mocap_odometry.position[0]) // 动捕数据是否更新且有效
					    && PX4_ISFINITE(_mocap_odometry.position[1])
					    && PX4_ISFINITE(_mocap_odometry.position[2]);
	const matrix::Vector3f mocap_position_received(_mocap_odometry.position[0], _mocap_odometry.position[1],
			_mocap_odometry.position[2]); // PX4 当前收到的错位动捕位置，不能直接当作 NED 使用。
	const matrix::Vector3f mocap_rigid_position_ned =
		transform_received_mocap_position_to_ned(
			mocap_position_received); // 真正的 NED 刚体原点位置 p_WR，单位 m。

	_vehicle_attitude_sub.update(&_vehicle_attitude); // 姿态缓存刷新；预测时使用当前有效姿态。
	const bool vehicle_attitude_valid = PX4_ISFINITE(_vehicle_attitude.q[0]) // 姿态四元数是否有效且不是全零
					    && PX4_ISFINITE(_vehicle_attitude.q[1])
					    && PX4_ISFINITE(_vehicle_attitude.q[2])
					    && PX4_ISFINITE(_vehicle_attitude.q[3])
					    && (fabsf(_vehicle_attitude.q[0]) + fabsf(_vehicle_attitude.q[1]) + fabsf(_vehicle_attitude.q[2])
						+ fabsf(_vehicle_attitude.q[3]) > 0.5f);
	// 当前机体 yaw 角，单位 rad
	const float current_yaw = vehicle_attitude_valid ? matrix::Eulerf(matrix::Quatf(_vehicle_attitude.q)).psi() : NAN;

	imu_sample_ts = (_vehicle_acceleration.timestamp_sample != 0) ? _vehicle_acceleration.timestamp_sample :
			_vehicle_acceleration.timestamp;

	if (has_new_mocap_position) {  // 一旦有有效的动捕数据就刷新计时器
		DEV_TIMER_StartTimer(&_mocap_update_timer, MOCAP_UPDATE_TIMEOUT_S);
		mocap_sample_ts = (_mocap_odometry.timestamp_sample != 0) ? _mocap_odometry.timestamp_sample :
				  _mocap_odometry.timestamp;
	}

	_manual_control_setpoint_sub.update(&_manual_control_setpoint); // 接收遥控器数据
	// manual_control 在 RC 样本超时后会发布 valid=false。
	const bool is_rc_connected = _manual_control_setpoint.valid ;

	const float alternative_speed = PX4_ISFINITE(_param_hy_alt_speed.get()) ? _param_hy_alt_speed.get() : 0.f;

	if (DEV_TIMER_TimeOut(&_mocap_update_timer)) {

		// 动捕数据断连，标记控制器需要重置
		_is_mrac_need_reset = true;
		_is_pid_need_reset = true;

		// 清空两种速度估计器
		_sliding_ready = false;
		_velocity_calc_sliding.reset();
		_velocity_calc_kalman.reset();
		_mocap_imu_position_ned = matrix::Vector3f(NAN, NAN, NAN);

		vehicle_thrust_setpoint_s thrust_sp{};
		// 这条 uORB 消息在本节点发布/入队的时间戳
		thrust_sp.timestamp = now;
		// 这条消息内容所基于的原始样本采集时间，通常来自传感器数据的时间标记
		thrust_sp.timestamp_sample = (mocap_sample_ts != 0) ? mocap_sample_ts : now;
		// hydro_thrust_setpoint 复用 vehicle_thrust_setpoint_s 结构体，但 xyz 单位是 N。
		// 因为没有动捕数据，用遥控器直接决定期望力。
		// 曹越代码中期望力范围限制在非负数。我想了想，他是对的。油门摇杆一般就是放在最下面，如果映射为-1的话，相当于在一般状态下就希望有个反向推力，不太妥当。
		const float manual_fx = is_rc_connected && PX4_ISFINITE(_manual_control_setpoint.throttle) ?
					(_manual_control_setpoint.throttle + 1.f) *
					.5f * _manual_thrust_fx_thr : 0.f; // 油门杆 [-1,1] 转成 [0,thr] 的手动 Fx 指令。
		const float manual_fz = is_rc_connected && PX4_ISFINITE(_manual_control_setpoint.pitch) ?
					-_manual_control_setpoint.pitch *
					_manual_thrust_fz_thr : 0.f; // 油门杆 [-1,1] 转成 [-thr,thr] 的手动 Fz 指令。
		// 与原 Rate 层用法一致：电池比例只缩放最终物理期望力，不改变控制器或遥控器内部状态。
		thrust_sp.xyz[0] = manual_fx * 2.f * _max_thrust * _battery_scale;
		thrust_sp.xyz[1] = 0.f;
		thrust_sp.xyz[2] = manual_fz * _max_thrust * _battery_scale;   // 水翼舵机最多就在45度
		_hydro_thrust_sp_pub.publish(thrust_sp);

		vehicle_attitude_setpoint_s att_sp{};  // 正常发布
		att_sp.timestamp = now;
		att_sp.roll_body = constrain_finite(_manual_control_setpoint.roll * _manual_roll_max, -_manual_roll_max,
						    _manual_roll_max);

		if (_param_hy_p_src.get() == 1) {
			// QGC 参数单位为 deg；转换为控制器使用的 rad，并再次限制到参数声明的安全范围。
			att_sp.pitch_body = math::constrain(_pitch_setpoint, -_manual_pitch_max, _manual_pitch_max);

		} else {
			// 遥控杆生成的 pitch 目标加上零位偏移；总目标继续受 HY_POS_P_MAX 限制。
			att_sp.pitch_body = constrain_finite(_manual_control_setpoint.aux1 * _manual_pitch_max, -_manual_pitch_max,
							     _manual_pitch_max);
		}

		// 当前 HydroAttitudeControl 采用 yaw-rate 控制，不消费 yaw_body；保留当前 yaw 仅用于消息语义和日志观察。
		att_sp.yaw_body = current_yaw;
		_attitude_sp_pub.publish(att_sp);

		// 动捕超时时速度估计不再可信，主动发布人工备用速度，防止分配器继续使用旧速度缓存。
		hydro_velocity_s hydro_velocity_msg{};
		hydro_velocity_msg.timestamp = now;
		hydro_velocity_msg.speed_squared = alternative_speed * alternative_speed;
		_hydro_velocity_pub.publish(hydro_velocity_msg);

		/* debug_array 发布 */
		if (now - _last_velocity_debug_pub >= DEBUG_ARRAY_INTERVAL_US) {  // 决定了发送频率
			_last_velocity_debug_pub = now;

			debug_array_s debug_msg{};
			debug_msg.timestamp = now;
			debug_msg.id = 6;  // 这个数字是随便取的。
			set_debug_array_name(debug_msg, "offline");

			debug_msg.data[0] = thrust_sp.xyz[0];
			debug_msg.data[1] = thrust_sp.xyz[2];
			debug_msg.data[2] = att_sp.roll_body;
			debug_msg.data[3] = att_sp.pitch_body;

			_velocity_debug_array_pub.publish(debug_msg);
		}

		// 动捕超时时无论本周期是否到达 debug_array 发布间隔，都必须结束本次控制循环。
		perf_end(_loop_perf);
		return;
	}

	_vehicle_status_sub.update(&_vehicle_status);  // 订阅vehicle_status话题
	const bool in_stab = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB);   // 自稳模式
	const bool in_manual = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_MANUAL);   // 手动模式

	matrix::Vector3f sliding_world{NAN, NAN, NAN}; // 滑窗世界系速度，单位 m/s
	matrix::Vector3f kalman_world{NAN, NAN, NAN};  // Kalman世界系速度，单位 m/s
	matrix::Vector3f sliding_body(NAN, NAN, NAN); // 滑窗 body FRD 速度，单位 m/s
	matrix::Vector3f kalman_body(NAN, NAN, NAN);  // Kalman body FRD 速度，单位 m/s

	// 滑窗速度估计参数
	VelocityCalc::Params sliding_params = _velocity_calc_params;

	// Kalman 速度估计参数
	VelocityCalc::Params kalman_params = _velocity_calc_params;

	const matrix::Vector3f accel_body(_vehicle_acceleration.xyz[0], _vehicle_acceleration.xyz[1],
					  _vehicle_acceleration.xyz[2]); // body FRD 加速度测量，单位 m/s^2，包含重力

	if (vehicle_attitude_valid) {

		const matrix::Quatf q_nb(_vehicle_attitude.q); // body 到世界系的姿态四元数
		const matrix::Vector3f lever_arm_RI_B = _velocity_calc_params.kalman.lever_arm_RI_R;
		// 把刚体原点换算到 IMU 原点。滑窗速度与深度控制都使用同一个物理参考点。
		_mocap_imu_position_ned = rigid_origin_to_imu_origin_ned(mocap_rigid_position_ned, q_nb, lever_arm_RI_B);

		if (has_imu_accel) {
			// IMU 有新数据时先做状态预测（高频）。
			(void)_velocity_calc_kalman.predict(imu_sample_ts, accel_body, q_nb, kalman_params);
		}

		if (has_new_mocap_position) {
			// 动捕有新数据时做测量修正（低频）。
			// Kalman 内部使用同一杆臂模型从刚体原点观测估计 IMU 原点状态，不能传入已补偿的位置以免双重补偿。
			(void)_velocity_calc_kalman.correct(mocap_sample_ts, mocap_rigid_position_ned, &q_nb,
							    kalman_params);

			// 将 IMU 原点位置送入三维滑窗，避免机器人纯转动时把刚体杆臂运动误判为平移速度。
			_sliding_ready = _velocity_calc_sliding.update(_mocap_imu_position_ned, mocap_sample_ts, sliding_params);
		}
	}

	kalman_world = _velocity_calc_kalman.kalmanInitialized() ? _velocity_calc_kalman.velocity() : kalman_world;
	sliding_world = _sliding_ready ? _velocity_calc_sliding.velocity() : sliding_world;

	if (vehicle_attitude_valid) {
		const matrix::Dcmf R_nb{matrix::Quatf(_vehicle_attitude.q)}; // body 到世界系旋转矩阵
		kalman_body = kalman_world.isAllFinite() ? R_nb.transpose() * kalman_world : kalman_body;
		sliding_body = sliding_world.isAllFinite() ?  R_nb.transpose() * sliding_world : sliding_body;
	}

	// 被控制器使用的世界系速度
	const matrix::Vector3f v_ned = (_velocity_method == VelocityCalc::Method::Kalman) ? kalman_world : sliding_world;
	// 被控制器使用的body速度
	const matrix::Vector3f v_body = (_velocity_method == VelocityCalc::Method::Kalman) ? kalman_body : sliding_body;

	_u = v_body(0);
	_w = v_body(2);
	_hdot = v_ned(2);

	// 把速度发布出去，控制分配会用到
	hydro_velocity_s hydro_velocity_msg{};
	hydro_velocity_msg.timestamp = now;

	if (PX4_ISFINITE(_u) && PX4_ISFINITE(_w)) {
		hydro_velocity_msg.speed_squared = _u * _u + _w * _w;

	} else {
		// 估算器尚未产生有效速度时发布人工备用速度；消息字段要求 (m/s)^2。
		hydro_velocity_msg.speed_squared = alternative_speed * alternative_speed;
	}

	_hydro_velocity_pub.publish(hydro_velocity_msg);

	// =====================
	// 发布期望力
	// =====================
	float depth_sp_view{}, depth_view{}, v_sp_view{}, v_view{};

	if (in_stab) {   // 自稳模式

		_vehicle_angular_velocity_sub.update(&_vehicle_angular_velocity);
		_hydro_allocation_residual_sub.update(&_hydro_allocation_residual);  // 订阅残差
		_q = _vehicle_angular_velocity.xyz[1];  // 机体 y 轴角速度 q，单位 rad/s
		_h = _mocap_imu_position_ned(2);  // IMU 原点的 NED 深度，向下为正。

		const bool control_state_valid = PX4_ISFINITE(_h) && PX4_ISFINITE(_hdot) && PX4_ISFINITE(_u)
						 && PX4_ISFINITE(_w) && PX4_ISFINITE(_q)
						 && vehicle_attitude_valid; // _u/_w 的坐标转换依赖有效姿态；复用上游完整检查，避免重复检查四元数分量。

		if (control_state_valid) {

			const float depth_sp = _param_hy_depth_sp.get();
			const float depth = _h;
			const float nu_h = _hdot; // 与 depth 同向（向下为正）

			const float v_sp = _param_hy_speed_sp.get();
			const float V_meas = std::sqrt(_u * _u + _w * _w);

			depth_sp_view = depth_sp;
			depth_view = depth;
			v_sp_view = v_sp;
			v_view = V_meas;

			if (_control_method == CONTROL_METHOD_PID) {

				_is_mrac_need_reset = true;

				if (_is_pid_need_reset) {
					// PID 首次 update() 会使用当前测量建立微分和时间基准。
					_depth_position_pid.reset();
					_depth_velocity_pid.reset();
					_speed_pid.reset();
					_is_pid_need_reset = false;
				}

				// 深度串级外环把深度误差转换为向下为正的速度目标，内环再把速度误差转换为 Fz。
				const float depth_velocity_sp = _depth_position_pid.update(depth_sp, depth, _depth_position_pid_params, 0.f);

				// DepthMRAC 中的常值不确定项以 -G_bar 进入控制量，PID 配平保持同一符号约定。
				const float depth_trim = PX4_ISFINITE(_G_bar) ? -_G_bar : 0.f;
				_fz_sp = _depth_velocity_pid.update(depth_velocity_sp, nu_h, _depth_velocity_pid_params, depth_trim);
				_fx_sp = _speed_pid.update(v_sp, V_meas, _speed_pid_params, v_sp);

			} else {

				_is_pid_need_reset = true;

				if (_is_mrac_need_reset) {
					// MRAC reset() 需要当前有效测量，因此在首个有效控制周期执行。
					_depth_mrac.reset(depth, nu_h, depth_sp, _G_bar);
					_speed_mrac.reset(V_meas, v_sp);
					_is_mrac_need_reset = false;
				}

				float residual_fx_raw = 0.0f;
				float residual_fz_raw = 0.0f;
				float target_fx = 0.0f;
				float target_fz = 0.0f;

				// hydro_allocator 通过专用 residual topic 发布 raw residual。
				const bool residual_fresh = (_hydro_allocation_residual.timestamp > 0u)
							    && (now >= _hydro_allocation_residual.timestamp)
							    && ((now - _hydro_allocation_residual.timestamp) <= RESIDUAL_TIMEOUT_US);
				const bool have_residual_input = residual_fresh
								 && PX4_ISFINITE(_hydro_allocation_residual.residual_fx)
								 && PX4_ISFINITE(_hydro_allocation_residual.residual_fz)
								 && PX4_ISFINITE(_hydro_allocation_residual.fx_cmd)
								 && PX4_ISFINITE(_hydro_allocation_residual.fz_cmd)
								 && _param_hy_res_disable.get() < 0.5f; // QGC 参数关闭残差通道时不使用残差输入。

				if (have_residual_input) {
					residual_fx_raw = _hydro_allocation_residual.residual_fx;
					residual_fz_raw = _hydro_allocation_residual.residual_fz;
					target_fx = _hydro_allocation_residual.fx_cmd;
					target_fz = _hydro_allocation_residual.fz_cmd;

					// 残差通道只做 freshness、死区和限幅，不再做滤波。
					_delta_fx = process_allocation_residual(residual_fx_raw, target_fx, _speed_adp_params.v_residual_deadzone,
										_speed_adp_params.v_residual_max);
					_delta_fz = process_allocation_residual(residual_fz_raw, target_fz, _depth_adp_params.h_residual_deadzone,
										_depth_adp_params.h_residual_max);

				} else {
					_delta_fx = 0.f;
					_delta_fz = 0.f;
				}

				const float Fb_z = _depth_mrac.compute_baseline(depth, nu_h, depth_sp, _m, _depth_adp_params);
				_fz_sp = _depth_mrac.update(_u, _w, _q, depth, nu_h, Fb_z, depth_sp, _m, _G_bar,
							    _depth_adp_params, _fz_min, _fz_max, _delta_fz);

				// 速度目标与深度目标一样直接来自 QGC 参数；V_meas 是合速度，因此 HY_SPEED_SP 只允许非负值。
				const float Fb_x = _speed_mrac.compute_baseline(V_meas, v_sp, _m, _speed_adp_params);
				_fx_sp = _speed_mrac.update(_u, _w, _q, Fb_x, v_sp, _m, _speed_adp_params,
							    _min_thrust, _max_thrust, _delta_fx);
			}

		} else {   // 如果没有获取完整的状态量，期望力改为遥控器给值。

			_is_mrac_need_reset = true;
			_is_pid_need_reset = true;

			const float manual_fx = is_rc_connected && PX4_ISFINITE(_manual_control_setpoint.throttle) ?
						(_manual_control_setpoint.throttle + 1.f) *
						.5f * _manual_thrust_fx_thr : 0.f; // 油门杆 [-1,1] 转成 [0,thr] 的手动 Fx 指令。
			const float manual_fz = is_rc_connected && PX4_ISFINITE(_manual_control_setpoint.pitch) ?
						-_manual_control_setpoint.pitch *
						_manual_thrust_fz_thr : 0.f; // 油门杆 [-1,1] 转成 [-thr,thr] 的手动 Fz 指令。
			// 与原 Rate 层用法一致：电池比例只缩放最终物理期望力，不改变控制器或遥控器内部状态。
			_fx_sp = manual_fx * 2.f * _max_thrust;
			_fz_sp = manual_fz * _max_thrust;   // 水翼舵机最多就在45度
		}

	} else if (in_manual) {   // 应该把控制器积分状态清零


		_is_mrac_need_reset = true;
		_is_pid_need_reset = true;

		const float manual_fx = is_rc_connected && PX4_ISFINITE(_manual_control_setpoint.throttle) ?
					(_manual_control_setpoint.throttle + 1.f) *
					.5f * _manual_thrust_fx_thr : 0.f; // 油门杆 [-1,1] 转成 [0,thr] 的手动 Fx 指令。
		const float manual_fz = is_rc_connected && PX4_ISFINITE(_manual_control_setpoint.pitch) ?
					-_manual_control_setpoint.pitch * _manual_thrust_fz_thr :
					0.f; // 油门杆 [-1,1] 转成 [-thr,thr] 的手动 Fz 指令。
		_fx_sp = manual_fx * 2.f * _max_thrust;
		_fz_sp = manual_fz *  _max_thrust;   // 水翼舵机最多就在45度

	} else {   // 其他情况下，期望力直接给0


		_is_mrac_need_reset = true;
		_fx_sp = 0.f;
		_fz_sp = 0.f;
	}

	vehicle_thrust_setpoint_s thrust_sp{};
	thrust_sp.timestamp = now;
	thrust_sp.timestamp_sample = (mocap_sample_ts != 0) ? mocap_sample_ts : now;
	// hydro_thrust_setpoint 复用 vehicle_thrust_setpoint_s 结构体，但 xyz 单位是 N。
	// 该 topic 只供自定义 hydro allocator 消费，不能接入 PX4 标准归一化 thrust 链。
	// 在消息出口统一施加电池补偿，STAB、MANUAL和零输出共用同一规则。
	thrust_sp.xyz[0] = _fx_sp * _battery_scale;
	thrust_sp.xyz[1] = 0.f;
	thrust_sp.xyz[2] = _fz_sp * _battery_scale;
	_hydro_thrust_sp_pub.publish(thrust_sp);

	vehicle_attitude_setpoint_s att_sp{};
	att_sp.timestamp = now;
	att_sp.roll_body = constrain_finite(_manual_control_setpoint.roll * _manual_roll_max,
					    -_manual_roll_max, _manual_roll_max);

	if (_param_hy_p_src.get() == 1) {
		// QGC 参数单位为 deg；转换为控制器使用的 rad，并再次限制到参数声明的安全范围。
		att_sp.pitch_body = math::constrain(_pitch_setpoint, -_manual_pitch_max, _manual_pitch_max);

	} else {
		// 遥控杆生成的 pitch 目标加上零位偏移；总目标继续受 HY_POS_P_MAX 限制。
		att_sp.pitch_body = constrain_finite(_manual_control_setpoint.aux1 * _manual_pitch_max, -_manual_pitch_max,
						     _manual_pitch_max);
	}

	// 当前 HydroAttitudeControl 采用 yaw-rate 控制，不消费 yaw_body；该字段不是航向保持目标。
	att_sp.yaw_body = current_yaw;
	// Fx/Fz 通过 hydro_thrust_setpoint 单独发布，单位是 N；不要写入标准归一化 thrust_body。
	_attitude_sp_pub.publish(att_sp);

	/* debug_array 发布 */
	if (now - _last_velocity_debug_pub >= DEBUG_ARRAY_INTERVAL_US) {  // 决定了发送频率
		_last_velocity_debug_pub = now;

		debug_array_s debug_msg{};
		debug_msg.timestamp = now;

		switch (_debug_array_type) {

		case DEBUG_ARRAY_TYPE_VELOCITY:
			debug_msg.id = DEBUG_ARRAY_TYPE_VELOCITY + 1;
			set_debug_array_name(debug_msg, "velocity");

			// data[0..2]   : 滑窗世界系速度 vx/vy/vz, m/s
			// data[3..5]   : Kalman世界系速度 vx/vy/vz, m/s
			// data[6..8]   : Kalman - 滑窗 的世界系速度差, m/s
			// data[9..11]  : 滑窗 body FRD 速度 u/v/w, m/s
			// data[12..14] : Kalman body FRD 速度 u/v/w, m/s
			// data[15..17] : Kalman - 滑窗 的 body FRD 速度差, m/s
			// data[18]     : 滑窗 ready 标志，1=有效，0=无效
			// data[19]     : Kalman ready 标志，1=有效，0=无效
			// data[20]     : 当前控制选择，0=滑窗，1=Kalman
			for (uint8_t axis = 0; axis < 3; axis++) {
				debug_msg.data[axis] = sliding_world(axis);
				debug_msg.data[axis + 3] = kalman_world(axis);
				debug_msg.data[axis + 6] = kalman_world(axis) - sliding_world(axis);
				debug_msg.data[axis + 9] = sliding_body(axis);
				debug_msg.data[axis + 12] = kalman_body(axis);
				debug_msg.data[axis + 15] = kalman_body(axis) - sliding_body(axis);
			}

			break;

		case DEBUG_ARRAY_TYPE_CONTROL :
			debug_msg.id = DEBUG_ARRAY_TYPE_CONTROL + 1;
			set_debug_array_name(debug_msg, "control");

			debug_msg.data[0] = _fx_sp;
			debug_msg.data[1] = v_sp_view;
			debug_msg.data[2] = v_view;
			debug_msg.data[3] = _fz_sp;
			debug_msg.data[4] = depth_sp_view;
			debug_msg.data[5] = depth_view;

			break;

		case DEBUG_ARRAY_TYPE_RESIDUAL:
			debug_msg.id = DEBUG_ARRAY_TYPE_RESIDUAL + 1;
			set_debug_array_name(debug_msg, "residual");
			break;

		default:

			break;
		}

		_velocity_debug_array_pub.publish(debug_msg);
	}

	perf_end(_loop_perf);
}

/**
 * @brief PX4 模块启动入口，创建模块对象并启动固定周期调度。
 *
 * @param argc CLI 参数数量，本函数当前不解析额外参数。
 * @param argv CLI 参数数组，本函数当前不解析额外参数。
 * @return PX4_OK 表示启动成功；PX4_ERROR 表示对象创建或初始化失败。
 *
 * @usage 由 `hydro_pos_control start` 命令间接调用。
 */
int HydroPositionControl::task_spawn(int argc, char *argv[])
{
	HydroPositionControl *instance = new HydroPositionControl();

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
 * @brief 处理模块自定义 CLI 命令。
 *
 * @param argc CLI 参数数量。
 * @param argv CLI 参数数组。
 * @return 当前没有自定义命令，始终打印 usage 并返回其结果。
 *
 * @usage 当用户输入非 start/stop/status 等默认命令时由 ModuleBase 调用。
 */
int HydroPositionControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

/**
 * @brief 打印 hydro_pos_control 模块用法说明。
 *
 * @param reason 可选错误原因；非空时先打印警告。
 * @return 0 表示 usage 打印完成。
 *
 * @usage CLI 参数错误或用户请求帮助时调用。
 */
int HydroPositionControl::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
HydroPositionControl.

- RC roll/pitch input -> hydro_attitude_setpoint roll/pitch angle setpoint
- Depth controller output -> hydro_thrust_setpoint z force setpoint
- Speed controller output -> hydro_thrust_setpoint x force setpoint
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("hydro_pos_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

/**
 * @brief hydro_pos_control 的 C 链接 CLI 入口。
 *
 * @param argc CLI 参数数量。
 * @param argv CLI 参数数组。
 * @return ModuleBase::main 的返回值，表示命令执行结果。
 *
 * @usage PX4 shell 执行 `hydro_pos_control ...` 时进入该函数，再分发到 start/stop/status/custom_command。
 */
extern "C" __EXPORT int hydro_pos_control_main(int argc, char *argv[])
{
	return HydroPositionControl::main(argc, argv);
}
