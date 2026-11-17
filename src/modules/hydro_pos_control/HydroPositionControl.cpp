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
static constexpr hrt_abstime TIMEOUT_DEPTH_PID_CONTINUITY_US{100000}; // 连续超时深度 PID 周期允许的最大调度间隔，单位 us。
static constexpr float STATE_UPDATE_TIMEOUT_S{2.0f}; // 当前所选位置/速度源最大允许断更时间，单位 s。
static constexpr hrt_abstime TIMEOUT_DEPTH_SAMPLE_MAX_AGE_US{static_cast<hrt_abstime>(STATE_UPDATE_TIMEOUT_S * 1e6f)}; // 超时备用深度计样本最大物理年龄，单位 us。
static constexpr int32_t DEBUG_ARRAY_RATE_MIN_HZ{0}; // debug_array 停发值，也是允许的最小整数频率。
static constexpr int32_t DEBUG_ARRAY_RATE_MAX_HZ{20}; // debug_array 允许的最大发送频率，单位 Hz。
static constexpr hrt_abstime MICROSECONDS_PER_SECOND{1000000}; // 把整数 Hz 换算为发送间隔时使用。
static constexpr int32_t DEBUG_ARRAY_TYPE_VELOCITY{0}; // debug_array 类型：速度估计对比。
static constexpr int32_t DEBUG_TYPE_PID_CONTROL{1}; // debug_array 类型：PID 目标、状态、分项和总输出。
static constexpr int32_t DEBUG_ARRAY_TYPE_RESIDUAL{2}; // debug_array 类型：分配残差输入和处理结果。
static constexpr int32_t DEBUG_ARRAY_TYPE_ACTUATOR{3}; // debug_array 类型：电机和舵机归一化输出。
static constexpr int32_t DEBUG_TYPE_MRAC_CONTROL{4}; // debug_array 类型：MRAC 状态、输出、残差和自适应参数。
static constexpr float TOTAL_FORWARD_THRUST_FACTOR{2.f}; // 左右两台推进器总纵向力上限相对单电机 HY_MAX_THRUST 的倍数。
static constexpr int32_t CONTROL_METHOD_PID{0}; // HY_CTRL_METHOD=0：深度 PID 直接输出 Fz，速度使用 PID。
static constexpr int32_t CONTROL_METHOD_MRAC{1}; // HY_CTRL_METHOD=1：深度和速度使用 MRAC。
static constexpr int32_t CONTROL_METHOD_CASCADED_PID{2}; // HY_CTRL_METHOD=2：深度使用位置-速度串级 PID。
static constexpr int32_t SPEED_SETPOINT_SOURCE_QGC{0}; // HY_V_SP_SRC=0：使用 HY_SPEED_SP。
static constexpr int32_t SPEED_SETPOINT_SOURCE_RC_THROTTLE{1}; // HY_V_SP_SRC=1：使用遥控器油门杆。
static constexpr int32_t STATE_SOURCE_MOCAP{0}; // HY_STATE_SRC=0：使用 hydro_mocap 动捕位置和滑窗速度。
static constexpr int32_t STATE_SOURCE_RTK_GPS{1}; // HY_STATE_SRC=1：使用 UART 差分 GPS 位置和水平地速。
static constexpr int32_t DEPTH_SOURCE_ESTIMATOR{0}; // DEPTH_SOURCE_ESTIMATOR=0：使用 深度计。
static constexpr int32_t DEPTH_SOURCE_RTK_GPS{1}; // DEPTH_SOURCE_RTK_GPS=1：使用 UART 差分 GPS 高度。
static constexpr uint8_t MINIMUM_DIFFERENTIAL_FIX_TYPE{4}; // 4=DGPS；5/6 分别为 RTK float/fixed。
static constexpr uint8_t MINIMUM_RTK_DATA_VALIDITY{rtk_gps_s::DATA_VALIDITY_MEDIUM}; // Hydro 只使用 2=MEDIUM 或 3=HIGH 的 GPS 字段。
static constexpr uint8_t MINIMUM_RTK_SATELLITES_USED{10}; // 参与当前位置解算的卫星数下限；tracked 数量不能替代 used。
static constexpr hrt_abstime RTK_COMPONENT_MAX_TIME_SKEW_US{250000}; // GPS 位置与回退分量允许的最大采样时差，单位 us。
static constexpr float AUX_SWITCH_POSITIVE_THRESHOLD{0.5f}; // 三段开关高位判定门限。
static constexpr float AUX_SWITCH_NEGATIVE_THRESHOLD{-0.5f}; // 三段开关低位判定门限。
static constexpr float DEPTH_SETPOINT_INCREMENT_MAX{0.06f}; // 深度目标允许的最大单次增量，单位 m。
static constexpr float SPEED_SETPOINT_INCREMENT_MAX{0.6f}; // 速度目标允许的最大单次增量，单位 m/s。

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

	// 初始化所选数据源 watchdog。若启动后一直没有完整有效状态，周期 Run() 会在超时后保持安全输出。
	DEV_TIMER_StartTimer(&_state_update_timer, STATE_UPDATE_TIMEOUT_S);
	DEV_TIMER_StartTimer(&_depth_update_timer, STATE_UPDATE_TIMEOUT_S);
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
 * @brief 功能：判断两个 GPS 分量的物理采样时间是否足够接近。
 *
 * @param first 输入参数：第一个非零 HRT 采样时间，单位 us。
 * @param second 输入参数：第二个非零 HRT 采样时间，单位 us。
 * @param maximum_difference 输入参数：允许的最大绝对时差，单位 us。
 * @return true 表示两个时间均有效且绝对差不超过门限。
 *
 * @usage UART 按 RMC > GNGGA > BESTNAVA 逐字段融合后，在进入控制器前再次检查时间一致性。
 */
static bool timestamps_are_close(hrt_abstime first, hrt_abstime second, hrt_abstime maximum_difference)
{
	if (first == 0 || second == 0) {
		return false;
	}

	const hrt_abstime difference = first > second ? first - second : second - first;
	return difference <= maximum_difference;
}

/**
 * @brief 功能：按三段 AUX 开关位置对 QGC 目标值施加一次正或负偏移。
 *
 * @param qgc_setpoint 输入参数：QGC 参数提供的基准目标值。
 * @param auxiliary_input 输入参数：归一化 AUX 通道，范围为 [-1, 1]。
 * @param increment 输入参数：QGC 配置的目标偏移量。
 * @param increment_max 输入参数：该通道允许的最大偏移量。
 * @return 输出参数：AUX 高位返回基准值加增量，低位返回基准值减增量；其余情况返回基准值。
 *
 * @usage 用于 aux5 深度目标和 aux6 速度目标。增量非有限、小于 0 或超过上限时禁止偏移。
 */
static float apply_aux_setpoint_increment(float qgc_setpoint, float auxiliary_input, float increment,
		float increment_max)
{
	const float finite_qgc_setpoint = PX4_ISFINITE(qgc_setpoint) ? qgc_setpoint : 0.f;
	const bool increment_valid = PX4_ISFINITE(increment) && (increment >= 0.f) && (increment <= increment_max);

	if (!increment_valid || !PX4_ISFINITE(auxiliary_input)) {
		return finite_qgc_setpoint;
	}

	if (auxiliary_input >= AUX_SWITCH_POSITIVE_THRESHOLD) {
		return finite_qgc_setpoint + increment;
	}

	if (auxiliary_input <= AUX_SWITCH_NEGATIVE_THRESHOLD) {
		return finite_qgc_setpoint - increment;
	}

	return finite_qgc_setpoint;
}

/**
 * @brief 功能：把 DEBUG_VECT 携带的 Motive 原始位置旋转到 NED 世界系。
 *
 * @param position_motive 输入参数：debug_send.data[0..2] 编码到 DEBUG_VECT x/y/z 的 Motive 原始位置，单位 m。
 * @return 输出参数：NED 世界系刚体原点位置，顺序为 North/East/Down，单位 m。
 *
 * @usage 用法：每次收到 hydro_mocap 时调用一次，后续滑窗和深度通道只能使用转换后的坐标。
 *
 * 坐标关系来自 Doc/坐标系对齐.pdf：
 * 1. Motive 原始世界系为 X/Z 水平、Y 竖直；
 * 2. debug_value 插件只封装 DEBUG_VECT，不执行 ENU->NED 坐标变换；
 * 3. 机器人实际需要的 NED 为 [z_m, -x_m, -y_m]。
 */
static matrix::Vector3f transform_raw_motive_position_to_ned(const matrix::Vector3f &position_motive)
{
	return matrix::Vector3f(position_motive(2), -position_motive(0), -position_motive(1));
}

/**
 * @brief 功能：只用 roll/pitch 对动捕深度做杆臂补偿，水平位置保持刚体原点测量。
 *
 * @param rigid_position_ned 输入参数：动捕刚体原点 R 在 NED 世界系中的位置 p_WR，单位 m。
 * @param roll 输入参数：机体 roll，单位 rad。
 * @param pitch 输入参数：机体 pitch，单位 rad。
 * @param lever_arm_RI_B 输入参数：从刚体原点 R 指向 IMU 原点 I、表达在 Body FRD 的杆臂 r_RI_B，单位 m。
 * @return 输出参数：x/y 为刚体原点、z 为杆臂补偿参考点的 NED 位置，单位 m。
 *
 * @usage 用法：新动捕样本到达且 roll/pitch 有效时调用；结果供滑窗速度和深度控制使用。
 *
 * R_NB 第三行只包含 roll/pitch，不包含 yaw，因此 z 杆臂补偿不依赖绝对航向。
 * 水平杆臂旋转需要同一世界基准下的 yaw；当前没有该信息，所以禁止对 x/y 做杆臂补偿。
 */
static matrix::Vector3f compensate_mocap_depth_without_yaw(const matrix::Vector3f &rigid_position_ned,
		float roll, float pitch, const matrix::Vector3f &lever_arm_RI_B)
{
	matrix::Vector3f compensated_position = rigid_position_ned;
	const float sin_roll = sinf(roll);
	const float cos_roll = cosf(roll);
	const float sin_pitch = sinf(pitch);
	const float cos_pitch = cosf(pitch);
	const float lever_depth_ned = -sin_pitch * lever_arm_RI_B(0)
				      + cos_pitch * sin_roll * lever_arm_RI_B(1)
				      + cos_pitch * cos_roll * lever_arm_RI_B(2); // R_NB 第三行与杆臂的点积。
	compensated_position(2) += lever_depth_ned;
	return compensated_position;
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
 * @brief 用同一组已接受深度样本的时间轴拟合实际深度和接收周期参考深度的位置与速度。
 *
 * @param depth_sample 实际深度轴已经接受的深度样本，NED向下为正，单位m。
 * @param sample_timestamp 当前所选状态源已接受位置样本的物理时间戳，单位 us。
 * @return true 表示本样本生成了共同平均时刻的有效成对状态；false 表示滑窗仍在预热或本样本无效。
 * @usage MRAC 运行期间，每个被实际深度轴接受的动捕样本调用一次；返回 false 时深度参数停止更新。
 *        该配对消除实际/参考两条滑窗的中心延迟差，但不补偿可变的MAVLink传输延迟。
 */
bool HydroPositionControl::update_paired_depth_state(float depth_sample, hrt_abstime sample_timestamp)
{
	const bool paired_state_updated = _paired_depth_window.update(depth_sample, _depth_mrac.get_reference_value(),
					  sample_timestamp, _velocity_calc_params.sliding_window);
	_paired_depth_state_valid = _paired_depth_window.state_valid();

	return paired_state_updated;
}

/**
 * @brief 发布本控制周期的深度 MRAC 自适应诊断数据。
 *
 * @param cycle 本周期时间戳、命令值和各处理阶段的有效性标志。
 * @return 无；消息通过 hydro_depth_mrac_debug 发布，默认 logger 按发布频率完整记录。
 * @usage 正常控制和所选状态源超时路径各调用一次；无效或未运行的数据显式写为 NAN/0。
 */
void HydroPositionControl::publish_depth_mrac_debug(const DepthMracDebugCycle &cycle)
{
	hydro_depth_mrac_debug_s debug{};
	debug.timestamp = cycle.timestamp;
	debug.timestamp_sample = cycle.timestamp_sample;
	debug.depth_setpoint = cycle.depth_setpoint;
	debug.depth = cycle.depth;
	debug.depth_velocity = cycle.depth_velocity;
	debug.depth_reference = _depth_mrac.get_reference_value();
	debug.depth_reference_velocity = _depth_mrac.get_reference_velocity();

	const matrix::Vector<float, 2> current_error = _depth_mrac.get_current_tracking_error();
	const matrix::Vector<float, 2> adaptation_error = _depth_mrac.get_adaptation_error();
	debug.current_position_error = cycle.mrac_active ? current_error(0) : NAN;
	debug.current_velocity_error = cycle.mrac_active ? current_error(1) : NAN;
	debug.aligned_timestamp_sample = 0;
	debug.aligned_depth = NAN;
	debug.aligned_depth_reference = NAN;
	debug.aligned_velocity = NAN;
	debug.aligned_velocity_reference = NAN;

	if (_paired_depth_state_valid) {
		const PairedDepthWindow::State &paired_state = _paired_depth_window.state();
		debug.aligned_timestamp_sample = paired_state.timestamp_sample;
		debug.aligned_depth = paired_state.depth;
		debug.aligned_depth_reference = paired_state.depth_reference;
		debug.aligned_velocity = paired_state.velocity;
		debug.aligned_velocity_reference = paired_state.velocity_reference;
	}

	debug.aligned_position_error = cycle.adaptation_error_valid ? adaptation_error(0) : NAN;
	debug.aligned_velocity_error = cycle.adaptation_error_valid ? adaptation_error(1) : NAN;
	debug.lyapunov_error_term = cycle.adaptation_error_valid ? _depth_mrac.get_adaptation_error_term() : NAN;
	debug.adaptation_dt = cycle.adaptation_dt;
	debug.q_velocity = _depth_adp_params.h_q_velocity;
	// MRAC 未运行时 _delta_fz 可能仍是上一个有效周期的缓存；发布 NAN，禁止把历史残差误判为当前输入。
	debug.allocation_residual = cycle.mrac_active ? _delta_fz : NAN;
	debug.baseline_force = cycle.baseline_force;
	debug.force_command_unscaled = cycle.force_command_unscaled;
	debug.force_command_published = cycle.force_command_published;
	debug.theta_norm = _depth_mrac.get_theta_norm();

	const matrix::Vector<float, 6> adaptive = _depth_mrac.get_adaptive_parameters();
	const matrix::Vector<float, 6> adaptive_dot = _depth_mrac.get_theta_dot();

	for (uint8_t index = 0; index < 6; ++index) {
		debug.adaptive[index] = adaptive(index);
		debug.adaptive_dot[index] = adaptive_dot(index);
	}

	debug.mocap_sample_accepted = cycle.mocap_sample_accepted;
	debug.depth_sample_accepted = cycle.depth_sample_accepted;
	debug.velocity_updated = cycle.velocity_updated;
	debug.aligned_state_updated = cycle.aligned_state_updated;
	debug.aligned_state_valid = _paired_depth_state_valid;
	debug.adaptation_error_valid = cycle.adaptation_error_valid;
	debug.adaptation_updated = cycle.mrac_active && _depth_mrac.adaptation_updated();
	debug.adaptation_in_deadzone = cycle.mrac_active && _depth_mrac.adaptation_in_deadzone();
	debug.adaptation_residual_frozen = cycle.mrac_active && _depth_mrac.adaptation_residual_frozen();
	debug.allocation_feedback_enabled = cycle.allocation_feedback_enabled;
	debug.adaptive_control_enabled = cycle.adaptive_control_enabled;
	debug.motor_output_enabled = cycle.motor_output_enabled;
	debug.mrac_state_valid = cycle.mrac_state_valid;
	debug.mrac_active = cycle.mrac_active;
	_hydro_depth_mrac_debug_pub.publish(debug);
}

/**
 * @brief 用当前测量重置位置控制模块的 PID 积分、MRAC 参考模型和自适应参数。
 *
 * @param 无。
 * @return 无。
 * @usage 未解锁、离开 STAB、控制状态无效或所选状态源超时时调用。
 */
void HydroPositionControl::reset_controllers()
{
	_depth_position_pid.reset();
	_depth_velocity_pid.reset();
	_speed_pid.reset();
	_paired_depth_window.reset();
	_paired_depth_state_valid = false;

	if (PX4_ISFINITE(_h) && PX4_ISFINITE(_hdot)) {
		// reset() 同时恢复自适应参数初值，并把深度参考模型设为当前深度及深度变化率。
		_depth_mrac.reset(_h, _hdot, _G_bar, _depth_adp_params.h_g1_initial, _depth_adp_params.h_g3_initial);
	}

	if (PX4_ISFINITE(_u)) {
		// SpeedMRAC::update() 使用水平速度模长 _u 作为被控状态，复位值必须与该状态定义一致。
		_speed_mrac.reset(_u);
	}

	// 测量无效时不伪造零初值；首个有效控制周期会再次用届时的当前测量执行 reset()。
	_is_pid_need_reset = true;
	_is_mrac_need_reset = true;
	_last_depth_mrac_adaptation_sample_timestamp = 0;
	_last_speed_mrac_adaptation_sample_timestamp = 0;
	// 控制器复位表示当前有效试验段已经中断；保留最终最大值，待下一有效段开始时重新定义 y0。
	_experiment_range_tracking_active = false;
}

/**
 * @brief 功能：清空运动数据源的坐标原点、样本时间轴、速度估计和控制器状态。
 *
 * @param 无。
 * @return 无。
 * @usage HY_STATE_SRC 或 HY_GPS_DE_SRC 改变后的首个 Run() 周期调用，防止不同源的位置原点、速度和时间戳交叉污染。
 */
void HydroPositionControl::reset_state_source()
{
	reset_controllers();
	_sliding_ready = false;
	_velocity_calc.reset();
	_position_ned = matrix::Vector3f(NAN, NAN, NAN);
	_u = NAN;
	_w = NAN;
	_hdot = NAN;
	_h = NAN;
	_last_state_sample_timestamp = 0;
	_last_depth_sample_timestamp = 0;
	_rtk_map_projection = MapProjection{};
	_rtk_reference_altitude_msl_m = NAN;
	_rtk_speed_m_s = NAN;
	// _rtk_velocity_ne = matrix::Vector2f(NAN, NAN);
	_rtk_velocity_down_m_s = NAN;
	DEV_TIMER_StartTimer(&_state_update_timer, STATE_UPDATE_TIMEOUT_S);
	DEV_TIMER_StartTimer(&_depth_update_timer, STATE_UPDATE_TIMEOUT_S);
	_state_source_reset_pending = false;
	_gps_de_source_reset_pending = false;
	_timeout_depth_pid.reset();
	_last_timeout_depth_pid_run = 0;
	_last_timeout_depth_sample_timestamp = 0;
	_last_timeout_depth_accepted_timestamp = 0;
	_timeout_depth_velocity_calc.reset();
	_timeout_depth = NAN;
	_timeout_depth_type = depth_estimated_s::DEPTH_TYPE_NUM;
	_state_timeout_active = false;
}

/**
 * @brief 发布控制周期对齐的论文试验数据。
 *
 * @param now 输入参数：本次 100 Hz 控制循环发布时间戳，单位 us。
 * @param velocity_ned 输入参数：当前滑窗 NED 速度 [vN,vE,vD]，单位 m/s。
 * @param attitude_euler 输入参数：当前机体 [roll,pitch,yaw] 欧拉角，单位 rad。
 * @param thrust_setpoint 输入参数：本周期实际发布给 HydroAllocator 的 Fx/Fz 命令，单位 N。
 * @param speed_setpoint 输入参数：本周期控制器使用的水平速度目标，单位 m/s。
 * @param depth_setpoint 输入参数：本周期控制器使用的 NED 深度目标，单位 m。
 * @param attitude_valid 输入参数：姿态四元数是否有效。
 * @param experiment_active 输入参数：本周期是否属于解锁、STAB、状态有效且电机开启的试验段。
 * @return 无；结果通过 hydro_experiment_data 发布并由 logger 全频记录。
 *
 * @usage Run() 完成本周期力命令计算后调用一次；函数同时维护当前试验段的最大横向速度和漂移。
 */
void HydroPositionControl::publish_experiment_data(hrt_abstime now, const matrix::Vector3f &velocity_ned,
		const matrix::Eulerf &attitude_euler,
		const vehicle_thrust_setpoint_s &thrust_setpoint, float speed_setpoint, float depth_setpoint,
		bool attitude_valid, bool experiment_active)
{
	const bool lateral_state_valid = PX4_ISFINITE(_position_ned(1)) && PX4_ISFINITE(velocity_ned(1));

	if (experiment_active && lateral_state_valid) {
		if (!_experiment_range_tracking_active) {
			// 有效试验段开始时，以当前 NED East 位置定义 y0，并把累计最大值初始化到本周期观测。
			_experiment_lateral_position_initial = _position_ned(1);
			_experiment_max_lateral_velocity = fabsf(velocity_ned(1));
			_experiment_max_lateral_drift = 0.f;
			_experiment_range_tracking_active = true;

		} else {
			_experiment_max_lateral_velocity = math::max(_experiment_max_lateral_velocity,
							   fabsf(velocity_ned(1)));
			_experiment_max_lateral_drift = math::max(_experiment_max_lateral_drift,
							fabsf(_position_ned(1) - _experiment_lateral_position_initial));
		}

	} else if (!experiment_active) {
		// 退出有效试验段后保留最终最大值供日志读取；下一段开始时再重新定义 y0 并清零。
		_experiment_range_tracking_active = false;
	}

	hydro_experiment_data_s experiment_data{};
	experiment_data.timestamp = now;
	experiment_data.speed_setpoint = speed_setpoint;
	experiment_data.speed = PX4_ISFINITE(_u) ? _u : NAN;
	experiment_data.depth_setpoint = depth_setpoint;
	experiment_data.depth = PX4_ISFINITE(_h) ? _h : NAN;
	experiment_data.speed_reference_model = _speed_mrac.get_reference_value();
	experiment_data.depth_reference_model = _depth_mrac.get_reference_value();
	experiment_data.fx_command = thrust_setpoint.xyz[0];
	experiment_data.fz_command = thrust_setpoint.xyz[2];
	// 论文中的 delta_x/delta_y 分别对应当前控制周期送入速度/深度 PCH 的处理后力残差。
	experiment_data.delta_x = _delta_fx;
	experiment_data.delta_y = _delta_fz;

	const matrix::Vector<float, 6> speed_adaptive = _speed_mrac.get_adaptive_parameters();
	const matrix::Vector<float, 6> depth_adaptive = _depth_mrac.get_adaptive_parameters();

	for (uint8_t index = 0; index < 6; ++index) {
		experiment_data.speed_adaptive[index] = speed_adaptive(index);
		experiment_data.depth_adaptive[index] = depth_adaptive(index);
	}

	// 试验航向与 NED North 对齐时，East 是横向 y；统计过程不使用绝对 yaw 做坐标旋转。
	experiment_data.max_lateral_velocity = _experiment_max_lateral_velocity;
	experiment_data.max_lateral_drift = _experiment_max_lateral_drift;

	experiment_data.roll = NAN;
	experiment_data.pitch = NAN;
	experiment_data.yaw = NAN;
	experiment_data.p = NAN;
	experiment_data.q = NAN;
	experiment_data.r = NAN;

	if (attitude_valid) {
		experiment_data.roll = attitude_euler.phi();
		experiment_data.pitch = attitude_euler.theta();
		// yaw 只作为试验范围证明所需的观测量保存，任何控制量和坐标变换都不得消费该字段。
		experiment_data.yaw = attitude_euler.psi();
	}

	const bool angular_velocity_valid = (_vehicle_angular_velocity.timestamp_sample != 0)
					    && PX4_ISFINITE(_vehicle_angular_velocity.xyz[0])
					    && PX4_ISFINITE(_vehicle_angular_velocity.xyz[1])
					    && PX4_ISFINITE(_vehicle_angular_velocity.xyz[2]);

	if (angular_velocity_valid) {
		// vehicle_angular_velocity.xyz 已表达在机体 FRD 坐标系，三个分量依次就是 p、q、r。
		experiment_data.p = _vehicle_angular_velocity.xyz[0];
		experiment_data.q = _vehicle_angular_velocity.xyz[1];
		experiment_data.r = _vehicle_angular_velocity.xyz[2];
	}

	_hydro_experiment_data_pub.publish(experiment_data);
}

/**
 * @brief 判断本周期是否应发布 debug_array，并推进下一次发布截止时间。
 *
 * @param now 输入参数：当前控制周期时间戳，单位 us。
 * @return true 表示本周期应发布；false 表示未到截止时间或 HY_DBG_RATE=0。
 *
 * @usage 正常控制和所选状态源超时两条 debug_array 路径在构造消息前调用，保证共用同一频率和停发规则。
 */
bool HydroPositionControl::should_publish_debug_array(hrt_abstime now)
{
	if (_debug_array_rate_hz <= DEBUG_ARRAY_RATE_MIN_HZ) {
		// 停发期间清除旧截止时间，重新启用后从新参数生效时刻开始计时。
		_next_debug_array_pub = 0;
		return false;
	}

	const hrt_abstime interval_us = MICROSECONDS_PER_SECOND /
					static_cast<hrt_abstime>(_debug_array_rate_hz); // 相邻发布截止时间的理论间隔。

	if (_next_debug_array_pub == 0) {
		_next_debug_array_pub = now + interval_us;
		return false;
	}

	if (now < _next_debug_array_pub) {
		return false;
	}

	const hrt_abstime overdue_us = now - _next_debug_array_pub; // 控制循环相对理论截止时间的迟到量。
	// 正常情况下从旧截止时间递推，可让 3 Hz 在 100 Hz 循环上以 330/340 ms 交替实现准确长期平均值。
	// 若模块阻塞超过一个完整周期，则从当前时刻重新排程，避免恢复后连续补发历史消息。
	_next_debug_array_pub = (overdue_us < interval_us) ? _next_debug_array_pub + interval_us : now + interval_us;
	return true;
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
	const bool requested_adaptive_control_enabled = _param_hy_adapt_en.get();

	if (requested_adaptive_control_enabled != _adaptive_control_enabled) {
		// 开关变化后必须清除旧 Lambda/Theta，避免重新启用时突然恢复历史自适应补偿。
		_is_mrac_need_reset = true;
	}

	_adaptive_control_enabled = requested_adaptive_control_enabled;
	// 算法参数结构沿用 float 使能字段，这里将布尔参数显式转换为 0/1。
	const float adaptive_enable = _adaptive_control_enabled ? 1.f : 0.f;

	_depth_adp_params.omega = _param_hy_d_omega.get();
	_depth_adp_params.zeta = _param_hy_d_zeta.get();
	// Q=diag(1,q_v) 中的 q_v；减小该值会降低速度跟踪误差对深度自适应方向的影响。
	_depth_adp_params.h_q_velocity = _param_hy_d_qv.get();
	_depth_adp_params.h_Lambda_min = _param_hy_d_lmin.get();
	_depth_adp_params.h_Lambda_max = 10.0f;
	_depth_adp_params.h_Theta_max = _param_hy_d_tmax.get();
	// HY_D_LDOT_MAX 独立约束标量 Lambda_dot 的绝对值，不参与五维 Theta_dot 范数限幅。
	_depth_adp_params.h_Lambda_dot_max = math::max(_param_hy_d_ldot_max.get(), 0.01f);
	// HY_D_TDOT_MAX 约束五维 Theta 的合成变化率，不约束单个分量，也不包含 Lambda_dot。
	_depth_adp_params.h_Theta_dot_max = math::max(_param_hy_d_tdot_max.get(), 0.01f);
	_depth_adp_params.h_err_deadzone = 0.01f;
	_depth_adp_params.h_residual_deadzone = 0.0f;
	_depth_adp_params.h_residual_max = 20.0f;
	_depth_adp_params.h_large_residual_threshold = 5.0f;
	_depth_adp_params.h_adaptive_enable = adaptive_enable;
	_depth_adp_params.freeze_adaptation_on_large_residual = 1.0f;
	_depth_adp_params.Gamma_diag(0) = _param_hy_d_g0.get();
	_depth_adp_params.Gamma_diag(1) = _param_hy_d_g1.get();
	_depth_adp_params.h_g1_initial = _param_hy_d_g1_initial.get();
	_depth_adp_params.Gamma_diag(2) = _param_hy_d_g2.get();
	_depth_adp_params.Gamma_diag(3) = _param_hy_d_g3.get();
	_depth_adp_params.h_g3_initial = _param_hy_d_g3_initial.get();
	_depth_adp_params.Gamma_diag(4) = _param_hy_d_g4.get();
	_depth_adp_params.Gamma_diag(5) = _param_hy_d_g5.get();

	_speed_adp_params.lambda = _param_hy_v_lambda.get();
	_speed_adp_params.v_Lambda_min = _param_hy_v_lmin.get();
	_speed_adp_params.v_Lambda_max = 10.0f;
	_speed_adp_params.v_Theta_max = _param_hy_v_tmax.get();
	// HY_V_LDOT_MAX 独立约束标量 Lambda_dot 的绝对值，不参与五维 Theta_dot 范数限幅。
	_speed_adp_params.v_Lambda_dot_max = math::max(_param_hy_v_ldot_max.get(), 0.01f);
	// HY_V_TDOT_MAX 约束五维 Theta 的合成变化率，不约束单个分量，也不包含 Lambda_dot。
	_speed_adp_params.v_Theta_dot_max = math::max(_param_hy_v_tdot_max.get(), 0.01f);
	_speed_adp_params.v_err_deadzone = 0.01f;
	_speed_adp_params.v_residual_deadzone = 0.0f;
	_speed_adp_params.v_residual_max = 20.0f;
	_speed_adp_params.v_large_residual_threshold = 5.0f;
	_speed_adp_params.v_adaptive_enable = adaptive_enable;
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
	_speed_pid_params.max_output = TOTAL_FORWARD_THRUST_FACTOR * _max_thrust;
	_speed_pid_params.integral_limit = _param_hy_v_pid_imax.get();
	_speed_pid_params.deadband = _param_hy_v_pid_db.get();

	// HY_DP_PID_* 共用同一组深度位置 PID 增益：串级模式输出速度目标，直接模式输出 Fz。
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

	// 直接深度 PID 使用相同增益，但输出和积分项的物理量是力，因此使用 Fz 限幅。
	_depth_direct_pid_params = _depth_position_pid_params;
	_depth_direct_pid_params.kff = 1.f; // 将 -HY_DP_PID_TRIM 作为直接 Fz 配平量原样叠加。
	_depth_direct_pid_params.min_output = _fz_min;
	_depth_direct_pid_params.max_output = _fz_max;

	_depth_velocity_pid_params.kp = _param_hy_dv_pid_p.get();
	_depth_velocity_pid_params.ki = _param_hy_dv_pid_i.get();
	_depth_velocity_pid_params.kd = _param_hy_dv_pid_d.get();
	_depth_velocity_pid_params.kff = _param_hy_dv_pid_ff.get();

	_depth_velocity_pid_params.min_output = _fz_min;
	_depth_velocity_pid_params.max_output = _fz_max;
	_depth_velocity_pid_params.integral_limit = _param_hy_dv_pid_imax.get();
	_depth_velocity_pid_params.deadband = _param_hy_dv_pid_db.get();

	const int32_t requested_control_method = math::constrain(_param_hy_ctrl_method.get(), CONTROL_METHOD_PID,
			CONTROL_METHOD_CASCADED_PID); // QGC 请求的 STAB 控制器模式。

	if (requested_control_method != _control_method) {
		// 直接 PID 和串级 PID 共用深度位置 PID 实例，但积分项单位不同，切换时必须清空。
		_is_pid_need_reset = true;
		_is_mrac_need_reset = true;
	}

	_control_method = requested_control_method;
	_speed_setpoint_source = math::constrain(_param_hy_v_sp_src.get(), SPEED_SETPOINT_SOURCE_QGC,
				 SPEED_SETPOINT_SOURCE_RC_THROTTLE);

	// 数据来源切换
	const int32_t requested_state_source = math::constrain(_param_hy_state_src.get(), STATE_SOURCE_MOCAP,
					       STATE_SOURCE_RTK_GPS);

	if (requested_state_source != _state_source) {
		_state_source = requested_state_source;
		_state_source_reset_pending = true;
	}

	// 当数据源是差分GPS时，深度来源切换
	const int32_t requested_gps_de_source = math::constrain(_param_hy_gps_de_src.get(), int32_t{0}, int32_t{1});

	if (requested_gps_de_source != _gps_de_source) {
		_gps_de_source = requested_gps_de_source;
		_gps_de_source_reset_pending = true;
	}

	const float configured_rc_speed_setpoint_max = _param_hy_v_sp_max.get();
	_rc_speed_setpoint_max = PX4_ISFINITE(configured_rc_speed_setpoint_max) ?
				 math::max(configured_rc_speed_setpoint_max, 0.f) : 0.f;

	// 滑窗样本数，限制在 VelocityCalc 支持范围
	_velocity_calc_params.sliding_window = static_cast<uint8_t>(math::constrain(_param_hy_vel_win.get(), int32_t{2}, int32_t{100}));
	// 滑窗跳点剔除最小门限，单位 m
	_velocity_calc_params.outlier_min_gate = math::max(_param_hy_pos_jmp_gate.get(), 0.01f);
	_mocap_lever_arm_body = matrix::Vector3f(_param_hy_moc_lev_x.get(), _param_hy_moc_lev_y.get(),
				_param_hy_moc_lev_z.get()); // 深度补偿使用的刚体原点到参考点杆臂。

	// 遥控杆到期望姿态角的映射幅值，参数单位为 deg，内部使用 rad。
	_manual_pitch_max = radians(_param_hy_pos_p_max.get());
	// HY_PSP_OFF 由 QGC 以 deg 配置；非法值回落为 0，内部统一缓存为 rad。
	_pitch_setpoint = PX4_ISFINITE(_param_hy_p_sp.get()) ? radians(_param_hy_p_sp.get()) : 0.f;
	_manual_roll_max = radians(_param_hy_pos_r_max.get());
	_manual_thrust_fx_thr = math::constrain(_param_hy_man_fx_thr.get(), 0.f, 1.f);
	_manual_thrust_fz_thr = math::constrain(_param_hy_man_fz_thr.get(), 0.f, 1.f);

	// QGC debug_array 类型选择：0=velocity，1=PID，2=residual，3=actuator，4=MRAC。
	_debug_array_type = math::constrain(_param_hy_dbg_type.get(), DEBUG_ARRAY_TYPE_VELOCITY, DEBUG_TYPE_MRAC_CONTROL);
	// QGC 只允许设置 0..5 的整数频率；频率改变后重新建立截止时间，避免沿用旧周期。
	const int32_t requested_debug_array_rate_hz = math::constrain(_param_hy_dbg_rate.get(), DEBUG_ARRAY_RATE_MIN_HZ,
			DEBUG_ARRAY_RATE_MAX_HZ);

	if (requested_debug_array_rate_hz != _debug_array_rate_hz) {
		_next_debug_array_pub = 0;
	}

	_debug_array_rate_hz = requested_debug_array_rate_hz;
}

/**
 * @brief 功能：连续维护独立深度计跳点校验和最后有效测量缓存，不影响正常控制。
 *
 * @param now 当前控制循环时刻，单位 us；候选测量读取 _hydro_depth 缓存。
 * @return true 表示本周期接受了新的有效深度计物理样本，否则为 false。
 * @usage 每个 Run() 更新订阅后调用一次；只校验测量，不计算或发布控制力。
 */
bool HydroPositionControl::update_timeout_depth_state(hrt_abstime now)
{
	const hrt_abstime sample_timestamp = _hydro_depth.timestamp_sample;
	const bool depth_type_valid = (_hydro_depth.type == depth_estimated_s::DEPTH_TYPE_PR)
				      || (_hydro_depth.type == depth_estimated_s::DEPTH_TYPE_LV);

	// 只消费估计器真正接受的测量时间；拒绝原始值时递增的发布/原始时间不能冒充新估计。
	if (!depth_type_valid || !PX4_ISFINITE(_hydro_depth.depth_estimated) || sample_timestamp == 0
	    || sample_timestamp > now || now - sample_timestamp >= TIMEOUT_DEPTH_SAMPLE_MAX_AGE_US) {
		return false;
	}

	if (_timeout_depth_type != _hydro_depth.type) {
		// 压力计和水位计的零点/时间轴不保证一致；只有实际换源才清空校验历史。
		_timeout_depth_velocity_calc.reset();
		_timeout_depth = NAN;
		_last_timeout_depth_sample_timestamp = 0;
		_last_timeout_depth_accepted_timestamp = 0;
		_timeout_depth_type = _hydro_depth.type;
		// 仅标记时间轴不连续；控制器是否复位仍由超时处理函数统一决定。
		_last_timeout_depth_pid_run = 0;
	}

	if (sample_timestamp <= _last_timeout_depth_sample_timestamp) {
		return false;
	}

	_last_timeout_depth_sample_timestamp = sample_timestamp;
	(void)_timeout_depth_velocity_calc.updateAxis(2, _hydro_depth.depth_estimated, sample_timestamp,
			_velocity_calc_params);
	const bool sample_accepted = _timeout_depth_velocity_calc.axis_sample_accepted(2);

	if (sample_accepted) {
		_timeout_depth = _hydro_depth.depth_estimated;
		_last_timeout_depth_accepted_timestamp = sample_timestamp;
	}

	return sample_accepted;
}

/**
 * @brief 功能：在数据源超时及恢复预热期间，独立发布深度 PID 或原手动备用控制。
 * @param context 本周期状态、目标及独立深度计校验结果。
 * @param[in,out] depth_mrac_debug 本周期诊断数据，填充备用控制结果并发布。
 * @return 无；发布力、姿态、备用速度和诊断数据，不清空正常测量窗口。
 * @usage Run() 进入超时/恢复预热分支后调用一次，随后立即返回。
 */
void HydroPositionControl::handle_state_timeout(const StateTimeoutContext &context,
		DepthMracDebugCycle &depth_mrac_debug)
{
	// 正常 PID/MRAC 在任何数据源超时周期都保持原有复位语义；超时深度 PID 使用独立实例保存连续状态。
	reset_controllers();
	_delta_fx = 0.f;
	_delta_fz = 0.f;
	_last_fx_cmd = 0.f;
	_last_fz_cmd = 0.f;

	// 深度计使用独立且连续校验的缓存；不能因进入超时分支或 PID 复位而丢失跳点历史。
	const bool timeout_depth_source_available = (_gps_de_source == DEPTH_SOURCE_ESTIMATOR)
			&& PX4_ISFINITE(_timeout_depth) && (_last_timeout_depth_accepted_timestamp != 0)
			&& (context.now >= _last_timeout_depth_accepted_timestamp)
			&& ((context.now - _last_timeout_depth_accepted_timestamp) < TIMEOUT_DEPTH_SAMPLE_MAX_AGE_US);
	const bool timeout_pid_continuous = (_last_timeout_depth_pid_run != 0)
					    && (context.now >= _last_timeout_depth_pid_run)
					    && ((context.now - _last_timeout_depth_pid_run) <= TIMEOUT_DEPTH_PID_CONTINUITY_US);
	const float timeout_depth = timeout_depth_source_available ? _timeout_depth : NAN; // 备用深度与正常 _h 分离，单位 m。

	const bool timeout_depth_pid_active = timeout_depth_source_available && context.armed && context.in_stab
					      && PX4_ISFINITE(timeout_depth);
	float force_x{0.f}; // 本超时周期电池补偿前的 Fx 指令，单位 N。
	float force_z{0.f}; // 本超时周期电池补偿前的 Fz 指令，单位 N。

	if (timeout_depth_pid_active) {
		if (!timeout_pid_continuous) {
			// 新的超时时段不能继承上一次断流期间的积分和微分状态。
			_timeout_depth_pid.reset();
		}

		if (!context.motor_output_enabled) {
			// 与正常直接 PID 一致：电机关闭时冻结积分，P/D/配平仍可生成垂向执行机构指令。
			_timeout_depth_pid.resetIntegral();
		}

		const float configured_depth_pid_trim = _param_hy_dp_pid_trim.get(); // QGC 配置的直接 PID 配平力，单位 N。
		const float depth_trim = PX4_ISFINITE(configured_depth_pid_trim) ? -configured_depth_pid_trim : 0.f;
		force_z = _timeout_depth_pid.update(context.depth_setpoint, timeout_depth, _depth_direct_pid_params, depth_trim,
						    context.motor_output_enabled, context.depth_sample_accepted,
						    _last_timeout_depth_accepted_timestamp);
		const float manual_fx = context.rc_connected && PX4_ISFINITE(_manual_control_setpoint.pitch) ?
					-_manual_control_setpoint.pitch * _manual_thrust_fx_thr : 0.f;
		force_x = manual_fx * TOTAL_FORWARD_THRUST_FACTOR * _max_thrust;
		_last_timeout_depth_pid_run = context.now;

	} else {
		// 特殊条件不完整时严格执行原有备用映射：固定 Fx，pitch 杆控制 Fz。
		_timeout_depth_pid.reset();
		_last_timeout_depth_pid_run = 0;
		const float manual_fx = context.armed && context.rc_connected ? _manual_thrust_fx_thr : 0.f;
		const float manual_fz = context.armed && context.rc_connected
					&& PX4_ISFINITE(_manual_control_setpoint.pitch) ?
					-_manual_control_setpoint.pitch * _manual_thrust_fz_thr : 0.f;
		force_x = manual_fx * TOTAL_FORWARD_THRUST_FACTOR * _max_thrust;
		force_z = manual_fz * _max_thrust;
	}

	vehicle_thrust_setpoint_s thrust_sp{};
	thrust_sp.timestamp = context.now;
	thrust_sp.timestamp_sample = timeout_depth_pid_active ? _last_timeout_depth_accepted_timestamp :
				     ((context.state_sample_timestamp != 0) ? context.state_sample_timestamp : context.now);
	thrust_sp.xyz[0] = force_x * _battery_scale;
	thrust_sp.xyz[1] = 0.f;
	thrust_sp.xyz[2] = force_z * _battery_scale;
	_hydro_thrust_sp_pub.publish(thrust_sp);

	vehicle_attitude_setpoint_s att_sp{};
	att_sp.timestamp = context.now;
	att_sp.roll_body = constrain_finite(_manual_control_setpoint.roll * _manual_roll_max, -_manual_roll_max,
					    _manual_roll_max);

	if (_param_hy_p_src.get() == 1) {
		att_sp.pitch_body = math::constrain(_pitch_setpoint, -_manual_pitch_max, _manual_pitch_max);

	} else {
		att_sp.pitch_body = constrain_finite(_manual_control_setpoint.aux1 * _manual_pitch_max, -_manual_pitch_max,
						     _manual_pitch_max);
	}

	att_sp.yaw_body = NAN;
	_attitude_sp_pub.publish(att_sp);

	hydro_velocity_s hydro_velocity_msg{};
	hydro_velocity_msg.timestamp = context.now;
	hydro_velocity_msg.speed_squared = context.alternative_speed * context.alternative_speed;
	_hydro_velocity_pub.publish(hydro_velocity_msg);

	depth_mrac_debug.timestamp_sample = timeout_depth_pid_active ? _last_timeout_depth_accepted_timestamp :
					    depth_mrac_debug.timestamp_sample;
	depth_mrac_debug.depth = timeout_depth;
	depth_mrac_debug.depth_velocity = NAN;
	depth_mrac_debug.depth_sample_accepted = context.depth_sample_accepted;
	depth_mrac_debug.mrac_state_valid = false;
	depth_mrac_debug.force_command_unscaled = force_z;
	depth_mrac_debug.force_command_published = thrust_sp.xyz[2];
	publish_depth_mrac_debug(depth_mrac_debug);

	if (should_publish_debug_array(context.now)) {
		debug_array_s debug_msg{};
		debug_msg.timestamp = context.now;
		debug_msg.id = 6;
		set_debug_array_name(debug_msg, "offline");
		// 深度沿用控制器的 NED Down 正方向；力均为电池补偿前的物理力。
		// 深度 PID 未运行时已复位，其总输出和积分输出均为 0，不混入手动备用 Fz。
		debug_msg.data[0] = context.depth_setpoint; // 深度目标值，单位 m。
		debug_msg.data[1] = timeout_depth; // 深度实际值，单位 m；无有效深度时为 NAN。
		debug_msg.data[2] = _timeout_depth_pid.get_last_output(); // 深度控制器限幅后的总输出，单位 N。
		debug_msg.data[3] = _timeout_depth_pid.get_iout(); // 深度控制器积分输出，单位 N。
		debug_msg.data[4] = force_x; // 速度通道期望力 Fx，单位 N。
		_velocity_debug_array_pub.publish(debug_msg);
	}
}

/**
 * @brief hydro_pos_control 主循环。
 *
 * @param 无；由 PX4 WorkQueue 按 CONTROL_RUN_INTERVAL_US 固定周期调度。
 *
 * @usage 该函数完成传感器/参数更新、所选位置源到速度估计，以及期望角度/期望力输出发布。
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
	DepthMracDebugCycle depth_mrac_debug{}; // 本周期专用话题数据，未进入对应处理阶段的字段保持 NAN/false。
	depth_mrac_debug.timestamp = now;

	// 参数更新
	parameter_update_s param_update;

	if (_parameter_update_sub.update(&param_update)) {
		updateParams();   // 把 PX4 参数系统中的最新值同步到这些 _param_hy_xxx 对象中。
		_update_cached_params_from_param_system();
	}

	if (_state_source_reset_pending || _gps_de_source_reset_pending) {
		reset_state_source();
	}

	hrt_abstime state_sample_ts =
		_last_state_sample_timestamp; // 最近接受的所选数据源物理采样时间戳，样本间隔期间保持不变。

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

	const bool is_mocap_updated = _hydro_mocap_sub.update(
					      &_hydro_mocap); // 接收最新动捕，未选中时也持续排空订阅。
	const bool is_rtk_gps_updated = _rtk_gps_sub.update(
						&_rtk_gps); // 接收 UART 按 RMC > GNGGA > BESTNAVA 逐字段择优后的状态。
	const bool is_depth_updated = _depth_estimated_sub.update(&_hydro_depth); // 接收最新深度传感器。
	const bool timeout_depth_sample_accepted = update_timeout_depth_state(now); // 连续校验独立深度计，正常控制期间也不丢失历史。

	const bool use_rtk_gps = _state_source == STATE_SOURCE_RTK_GPS;
	const bool use_depth_estimator = use_rtk_gps && (_gps_de_source == DEPTH_SOURCE_ESTIMATOR);
	const bool selected_source_updated = use_rtk_gps ? is_rtk_gps_updated : is_mocap_updated;

	matrix::Vector3f selected_position_ned{NAN, NAN, NAN}; // 本帧主位置源转换后的局部 NED 位置，单位 m；RTK 模式先只填 N/E。
	matrix::Vector2f received_rtk_velocity_ne{NAN, NAN}; // 与本帧 GPS 位置同历元的 North/East 地速，单位 m/s。
	float received_rtk_speed_m_s{NAN}; // 与本帧 GPS 位置同历元的水平地速模长，单位 m/s。
	float received_rtk_velocity_down_m_s{NAN}; // BESTNAVA NED Down 垂速；RMC/GNGGA 本身不提供该字段。
	float received_depth_m{NAN}; // 本周期所选深度源的新候选值，NED Down 为正，单位 m。
	hrt_abstime received_state_sample_ts{0}; // 本周期主位置/水平速度状态的物理采样时间，单位 us。
	hrt_abstime received_depth_sample_ts{0}; // 本周期所选深度源自己的物理采样时间，单位 us。
	bool selected_depth_source_updated{false}; // 所选深度源本周期是否发布了新 uORB 样本。
	bool selected_depth_valid{false}; // 所选深度候选值、质量和物理时间戳是否可用于控制。
	bool selected_state_valid{false};

	if (use_rtk_gps) {
		const hrt_abstime position_sample_ts = (_rtk_gps.timestamp_sample != 0) ?
						       _rtk_gps.timestamp_sample : _rtk_gps.timestamp;
		const hrt_abstime altitude_sample_ts = _rtk_gps.timestamp_altitude_sample;
		const hrt_abstime horizontal_velocity_sample_ts = (_rtk_gps.timestamp_velocity_sample != 0) ?
				_rtk_gps.timestamp_velocity_sample : position_sample_ts;
		const hrt_abstime velocity_ne_sample_ts = (_rtk_gps.timestamp_velocity_ne_sample != 0) ?
				_rtk_gps.timestamp_velocity_ne_sample : horizontal_velocity_sample_ts;
		// 位置和地速是必选主状态；高度与 NE 速度按各自择优结果使用独立时间戳。
		received_state_sample_ts = (position_sample_ts < horizontal_velocity_sample_ts) ?
					   position_sample_ts : horizontal_velocity_sample_ts;
		const hrt_abstime newest_primary_sample_ts = (position_sample_ts > horizontal_velocity_sample_ts) ?
				position_sample_ts : horizontal_velocity_sample_ts;
		const bool rtk_primary_times_valid = received_state_sample_ts != 0
						     && newest_primary_sample_ts >= received_state_sample_ts
						     && (newest_primary_sample_ts - received_state_sample_ts) <= RTK_COMPONENT_MAX_TIME_SKEW_US;
		// 水平主状态只要求经纬度和地速；所选深度源在下方使用自己的质量和时间戳独立准入。
		const bool rtk_horizontal_fields_reliable =
			_rtk_gps.latitude_validity >= MINIMUM_RTK_DATA_VALIDITY
			&& _rtk_gps.longitude_validity >= MINIMUM_RTK_DATA_VALIDITY
			&& _rtk_gps.speed_validity >= MINIMUM_RTK_DATA_VALIDITY;
		const bool rtk_solution_reliable = _rtk_gps.fix_type >= MINIMUM_DIFFERENTIAL_FIX_TYPE
						   && _rtk_gps.satellites_used >= MINIMUM_RTK_SATELLITES_USED;
		const bool rtk_state_valid = rtk_horizontal_fields_reliable && rtk_solution_reliable
					     && rtk_primary_times_valid
					     && PX4_ISFINITE(_rtk_gps.latitude_deg)
					     && PX4_ISFINITE(_rtk_gps.longitude_deg)
					     && PX4_ISFINITE(_rtk_gps.speed_m_s);

		if (selected_source_updated && rtk_state_valid) {
			if (!_rtk_map_projection.isInitialized()) {
				// GPS 模式只用切换后的首个新差分状态定义局部 N/E 原点，深度源另行定义 D。
				_rtk_map_projection.initReference(_rtk_gps.latitude_deg, _rtk_gps.longitude_deg,
								  received_state_sample_ts);
			}

			_rtk_map_projection.project(_rtk_gps.latitude_deg, _rtk_gps.longitude_deg,
						    selected_position_ned(0), selected_position_ned(1));
			received_rtk_speed_m_s = _rtk_gps.speed_m_s;

			// 这个条件会经常不成立,因为航向角经常无效
			if (_rtk_gps.velocity_n_validity >= MINIMUM_RTK_DATA_VALIDITY
			    && _rtk_gps.velocity_e_validity >= MINIMUM_RTK_DATA_VALIDITY
			    && PX4_ISFINITE(_rtk_gps.velocity_ne_m_s[0])
			    && PX4_ISFINITE(_rtk_gps.velocity_ne_m_s[1])) {
				if (timestamps_are_close(received_state_sample_ts, velocity_ne_sample_ts,
							 RTK_COMPONENT_MAX_TIME_SKEW_US)) {
					received_rtk_velocity_ne = matrix::Vector2f(_rtk_gps.velocity_ne_m_s[0],
								   _rtk_gps.velocity_ne_m_s[1]);
				}
			}

			const hrt_abstime vertical_velocity_sample_ts = (_rtk_gps.timestamp_velocity_down_sample != 0) ?
					_rtk_gps.timestamp_velocity_down_sample : horizontal_velocity_sample_ts;

			if (_rtk_gps.velocity_down_validity >= MINIMUM_RTK_DATA_VALIDITY
			    && PX4_ISFINITE(_rtk_gps.velocity_down_m_s)
			    && timestamps_are_close(received_state_sample_ts, vertical_velocity_sample_ts,
						    RTK_COMPONENT_MAX_TIME_SKEW_US)) {
				received_rtk_velocity_down_m_s = _rtk_gps.velocity_down_m_s;
			}

			selected_state_valid = PX4_ISFINITE(selected_position_ned(0))
					       && PX4_ISFINITE(selected_position_ned(1));
		}

		if (use_depth_estimator) {
			selected_depth_source_updated = is_depth_updated;
			received_depth_sample_ts = _hydro_depth.timestamp_sample;
			received_depth_m = _hydro_depth.depth_estimated;
			selected_depth_valid = (_hydro_depth.type < depth_estimated_s::DEPTH_TYPE_NUM)
					       && received_depth_sample_ts != 0 && received_depth_sample_ts <= now
					       && now - received_depth_sample_ts < TIMEOUT_DEPTH_SAMPLE_MAX_AGE_US
					       && PX4_ISFINITE(received_depth_m);

		} else {
			selected_depth_source_updated = is_rtk_gps_updated;
			received_depth_sample_ts = altitude_sample_ts;
			const bool rtk_altitude_valid = rtk_solution_reliable
							&& _rtk_gps.altitude_validity >= MINIMUM_RTK_DATA_VALIDITY
							&& received_depth_sample_ts != 0
							&& PX4_ISFINITE(_rtk_gps.altitude_msl_m);

			if (rtk_altitude_valid) {
				if (!PX4_ISFINITE(_rtk_reference_altitude_msl_m)) {
					// GPS 深度以切换后第一个有效高度为 Down=0，禁止复用上一个深度源的零点。
					_rtk_reference_altitude_msl_m = _rtk_gps.altitude_msl_m;
				}

				received_depth_m = static_cast<float>(_rtk_reference_altitude_msl_m
								      - _rtk_gps.altitude_msl_m);
				selected_depth_valid = PX4_ISFINITE(received_depth_m);
			}
		}

	} else {
		received_state_sample_ts = (_hydro_mocap.timestamp_sample != 0) ?
					   _hydro_mocap.timestamp_sample : _hydro_mocap.timestamp;
		const matrix::Vector3f position_motive(_hydro_mocap.position_motive[0], _hydro_mocap.position_motive[1],
						       _hydro_mocap.position_motive[2]);
		selected_state_valid = position_motive.isAllFinite();

		if (selected_state_valid) {
			// Motive 原始 [x,y,z] 到真正 NED 刚体原点位置 p_WR，单位 m。
			selected_position_ned = transform_raw_motive_position_to_ned(position_motive);
		}
	}

// 必须在可能重启定时器之前保存，用于识别所选数据源断流恢复首帧。
	const bool state_watchdog_timed_out_before_update = DEV_TIMER_TimeOut(&_state_update_timer);
	const bool state_sample_timestamp_advanced = (received_state_sample_ts != 0)
			&& ((_last_state_sample_timestamp == 0) || (received_state_sample_ts > _last_state_sample_timestamp));
// 动捕发送端重启时物理时间戳可能回退；只有 watchdog 已超时才允许建立新时间轴。
	const bool state_sample_timestamp_restarted = state_watchdog_timed_out_before_update
			&& (received_state_sample_ts != 0) && (_last_state_sample_timestamp != 0)
			&& (received_state_sample_ts < _last_state_sample_timestamp);
	const bool state_sample_timestamp_new = state_sample_timestamp_advanced || state_sample_timestamp_restarted;
	const bool has_new_state_sample = selected_source_updated && state_sample_timestamp_new && selected_state_valid;
	const bool depth_watchdog_timed_out_before_update = DEV_TIMER_TimeOut(&_depth_update_timer);
	const bool depth_sample_timestamp_advanced = (received_depth_sample_ts != 0)
			&& ((_last_depth_sample_timestamp == 0) || (received_depth_sample_ts > _last_depth_sample_timestamp));
	const bool depth_sample_timestamp_restarted = depth_watchdog_timed_out_before_update
			&& (received_depth_sample_ts != 0) && (_last_depth_sample_timestamp != 0)
			&& (received_depth_sample_ts < _last_depth_sample_timestamp);
	const bool depth_sample_timestamp_new = depth_sample_timestamp_advanced || depth_sample_timestamp_restarted;
	const bool has_new_depth_sample = use_rtk_gps && selected_depth_source_updated
					  && depth_sample_timestamp_new && selected_depth_valid;

// 只从姿态缓存提取 roll/pitch，绝对 yaw 禁止进入速度计算。
	_vehicle_attitude_sub.update(&_vehicle_attitude);
	const bool tilt_attitude_valid = PX4_ISFINITE(_vehicle_attitude.q[0]) // 姿态四元数是否有效且不是全零
					 && PX4_ISFINITE(_vehicle_attitude.q[1])
					 && PX4_ISFINITE(_vehicle_attitude.q[2])
					 && PX4_ISFINITE(_vehicle_attitude.q[3])
					 && (fabsf(_vehicle_attitude.q[0]) + fabsf(_vehicle_attitude.q[1]) + fabsf(_vehicle_attitude.q[2])
					     + fabsf(_vehicle_attitude.q[3]) > 0.5f);
	const matrix::Eulerf attitude_euler = tilt_attitude_valid ? matrix::Eulerf(matrix::Quatf(_vehicle_attitude.q)) :
					      matrix::Eulerf{}; // 只读取 phi/theta；psi 不参与任何位置或速度计算。

	if (has_new_state_sample) {  // 只有完整有效且时间戳新的所选源状态才刷新 watchdog。
		if (state_watchdog_timed_out_before_update) {
			// 水平断流恢复只清空对应时间轴；GPS 的独立深度轴仍可能连续有效，不能一并丢弃。
			_sliding_ready = false;

			if (use_rtk_gps) {
				_velocity_calc.resetAxisState(0);
				_velocity_calc.resetAxisState(1);
				_position_ned(0) = NAN;
				_position_ned(1) = NAN;

			} else {
				_velocity_calc.reset();
				_position_ned = matrix::Vector3f(NAN, NAN, NAN);
			}

			_rtk_speed_m_s = NAN;
			_rtk_velocity_ne = matrix::Vector2f(NAN, NAN);
			_rtk_velocity_down_m_s = NAN;
		}

		_last_state_sample_timestamp = received_state_sample_ts;
		state_sample_ts = received_state_sample_ts;
		DEV_TIMER_StartTimer(&_state_update_timer, STATE_UPDATE_TIMEOUT_S);
	}

	if (has_new_depth_sample) {
		if (depth_watchdog_timed_out_before_update) {
			// 深度源断流恢复后只清空 D 轴时间序列；RTK 水平原点和速度缓存保持独立。
			_velocity_calc.resetAxisState(2);
			_position_ned(2) = NAN;
		}

		_last_depth_sample_timestamp = received_depth_sample_ts;
		DEV_TIMER_StartTimer(&_depth_update_timer, STATE_UPDATE_TIMEOUT_S);
	}

	_manual_control_setpoint_sub.update(&_manual_control_setpoint); // 接收遥控器数据
	const bool is_rc_connected = _manual_control_setpoint.valid; // manual_control在RC 本超时后会发布valid=false
// RC 无效时把 AUX 视为中位，禁止沿用缓存的目标偏移。
	const float depth_setpoint_aux = is_rc_connected ? _manual_control_setpoint.aux5 : 0.f;
	const float speed_setpoint_aux = is_rc_connected ? _manual_control_setpoint.aux6 : 0.f;
	const float depth_sp = apply_aux_setpoint_increment(_param_hy_depth_sp.get(), depth_setpoint_aux,
			       _param_hy_d_sp_inc.get(), DEPTH_SETPOINT_INCREMENT_MAX);
	float v_sp{0.f}; // 本周期唯一的速度目标，后续 PID、MRAC 和遥测共用。

	if (_speed_setpoint_source == SPEED_SETPOINT_SOURCE_RC_THROTTLE) {
		// HY_V_SP_SRC 优先：选择遥控油门源时完全绕过 HY_SPEED_SP 和 aux6 增量。
		const float normalized_throttle = is_rc_connected && PX4_ISFINITE(_manual_control_setpoint.throttle) ?
						  math::constrain((_manual_control_setpoint.throttle + 1.f) * 0.5f, 0.f, 1.f) : 0.f;
		v_sp = normalized_throttle * _rc_speed_setpoint_max;

	} else {
		// 只有 QGC 速度源允许 aux6 在 HY_SPEED_SP 基础上施加偏移。
		v_sp = math::max(apply_aux_setpoint_increment(_param_hy_speed_sp.get(), speed_setpoint_aux,
				 _param_hy_v_sp_inc.get(), SPEED_SETPOINT_INCREMENT_MAX),
				 0.f); // 水平速度模长目标不能为负。
	}

	_vehicle_status_sub.update(
		&_vehicle_status); // 状态源超时分支也需要解锁状态，因此在分支前刷新。
	const bool in_stab = (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB); // 自稳闭环模式。
	const bool armed = (_vehicle_status.arming_state ==
			    vehicle_status_s::ARMING_STATE_ARMED); // 只有解锁后才允许 PID/MRAC 运行。

	const bool motor_output_enabled = armed && hydro_control::is_motor_output_enabled(
			is_rc_connected, _manual_control_setpoint.throttle);
	const bool motor_output_state_changed = (motor_output_enabled != _motor_output_enabled_last);
	const bool motor_output_started = motor_output_enabled && !_motor_output_enabled_last;
	_motor_output_enabled_last = motor_output_enabled;
	depth_mrac_debug.timestamp_sample = use_rtk_gps ? _last_depth_sample_timestamp : state_sample_ts;
	depth_mrac_debug.depth_setpoint = depth_sp;
	depth_mrac_debug.adaptive_control_enabled = _depth_adp_params.h_adaptive_enable > 0.5f;
	depth_mrac_debug.motor_output_enabled = motor_output_enabled;

	const float alternative_speed = PX4_ISFINITE(_param_hy_alt_speed.get()) ? _param_hy_alt_speed.get() : 0.f;

	const bool state_timed_out = DEV_TIMER_TimeOut(&_state_update_timer);
	const bool selected_depth_timed_out = use_rtk_gps && (DEV_TIMER_TimeOut(&_depth_update_timer)
					    || (use_depth_estimator && !selected_depth_valid)); // 估计年龄按接受时间检查，不能由延迟发布延长。

	matrix::Vector3f sliding_world{NAN, NAN, NAN}; // 滑窗世界系速度，单位 m/s
	bool state_sample_accepted_this_cycle{false}; // 本周期所选数据源位置是否被实际速度滑窗接受。
	bool depth_sample_accepted_this_cycle{false}; // 本周期深度轴是否被实际速度滑窗接受。
	bool speed_measurement_updated_this_cycle{false}; // 本周期是否产生了新的水平速度测量，供速度 PID/MRAC 计时。
	bool depth_velocity_updated_this_cycle{false}; // 本周期是否由新深度物理样本重新拟合了垂向速度。
	float depth_sample_this_cycle{NAN}; // 本周期送入实际深度轴滑窗的局部 Down 位置，单位 m。
	hrt_abstime depth_sample_timestamp_this_cycle{0}; // 深度样本自身时间；RTK 模式按 HY_GPS_DE_SRC 选择 GPS 或深度计时间。

	if (has_new_state_sample && use_rtk_gps) {
		(void)_velocity_calc.updateAxis(0, selected_position_ned(0), state_sample_ts, _velocity_calc_params);
		const bool north_sample_accepted = _velocity_calc.axis_sample_accepted(0);
		const bool north_velocity_updated = _velocity_calc.axisVelocityUpdated(0);
		(void)_velocity_calc.updateAxis(1, selected_position_ned(1), state_sample_ts, _velocity_calc_params);
		const bool east_sample_accepted = _velocity_calc.axis_sample_accepted(1);
		const bool east_velocity_updated = _velocity_calc.axisVelocityUpdated(1);
		state_sample_accepted_this_cycle = north_sample_accepted && east_sample_accepted;

		if (state_sample_accepted_this_cycle) {
			// RTK 水平位置只更新 N/E；D 轴由所选深度源按自己的时间戳独立更新。
			_position_ned(0) = selected_position_ned(0);
			_position_ned(1) = selected_position_ned(1);
			_rtk_speed_m_s = received_rtk_speed_m_s;
			_rtk_velocity_ne = received_rtk_velocity_ne;
			_rtk_velocity_down_m_s = received_rtk_velocity_down_m_s;
		}

		speed_measurement_updated_this_cycle = north_velocity_updated && east_velocity_updated;

	} else if (has_new_state_sample && tilt_attitude_valid) {
		const matrix::Vector3f position_ned_candidate = compensate_mocap_depth_without_yaw(selected_position_ned,
				attitude_euler.phi(), attitude_euler.theta(), _mocap_lever_arm_body);
		_sliding_ready = _velocity_calc.update(position_ned_candidate, state_sample_ts, _velocity_calc_params);
		state_sample_accepted_this_cycle = _velocity_calc.sample_accepted();
		depth_sample_accepted_this_cycle = _velocity_calc.axis_sample_accepted(2);
		depth_velocity_updated_this_cycle = _velocity_calc.axisVelocityUpdated(2);
		speed_measurement_updated_this_cycle = _sliding_ready && _velocity_calc.velocity_updated();

		if (depth_sample_accepted_this_cycle) {
			depth_sample_this_cycle = position_ned_candidate(2);
			depth_sample_timestamp_this_cycle = state_sample_ts;
		}

		if (state_sample_accepted_this_cycle) {
			// 跳点被拒绝时保持旧位置和速度，禁止向控制器注入时间不一致的状态组合。
			_position_ned = position_ned_candidate;
		}

	} else if (has_new_state_sample) {
		// 深度参考点补偿所需的 roll/pitch 无效时立即撤销速度有效性，禁止继续消费旧缓存。
		_sliding_ready = false;
		_velocity_calc.reset();
		_position_ned = matrix::Vector3f(NAN, NAN, NAN);
	}

	if (has_new_depth_sample) {
		(void)_velocity_calc.updateAxis(2, received_depth_m, received_depth_sample_ts, _velocity_calc_params);
		depth_sample_accepted_this_cycle = _velocity_calc.axis_sample_accepted(2);
		depth_velocity_updated_this_cycle = _velocity_calc.axisVelocityUpdated(2);

		if (depth_sample_accepted_this_cycle) {
			_position_ned(2) = received_depth_m;
			depth_sample_this_cycle = received_depth_m;
			depth_sample_timestamp_this_cycle = received_depth_sample_ts;
		}
	}

	if (use_rtk_gps) {
		_sliding_ready = _velocity_calc.axisVelocityValid(0)
				 && _velocity_calc.axisVelocityValid(1)
				 && _velocity_calc.axisVelocityValid(2);
	}

// uORB 字段名为兼容已有日志保留 mocap，但其语义是当前 HY_STATE_SRC 样本是否被接受。
	depth_mrac_debug.mocap_sample_accepted = state_sample_accepted_this_cycle;
	depth_mrac_debug.depth_sample_accepted = depth_sample_accepted_this_cycle;
	depth_mrac_debug.velocity_updated = depth_velocity_updated_this_cycle;

	sliding_world = _sliding_ready ? _velocity_calc.velocity() : sliding_world;

	if (_sliding_ready && use_rtk_gps) {
		if (_rtk_velocity_ne.isAllFinite()) {
			// UART 已对水平地速按字段有效性和 RMC > GNGGA > BESTNAVA 顺序择优。
			sliding_world(0) = _rtk_velocity_ne(0);
			sliding_world(1) = _rtk_velocity_ne(1);
		}

		if ((_gps_de_source == DEPTH_SOURCE_RTK_GPS) && PX4_ISFINITE(_rtk_velocity_down_m_s)) {
			// BESTNAVA 原始垂速向上为正，UART 话题已转为 NED Down 后才能在此直接替换滑窗垂速。
			sliding_world(2) = _rtk_velocity_down_m_s;
		}
	}

	const bool sliding_world_valid = sliding_world.isAllFinite();
// 两个数据源都只形成 yaw 无关的水平速度模长，禁止投影到未对齐绝对 yaw 的 body-x/body-y。
	_u = sliding_world_valid ? ((use_rtk_gps && PX4_ISFINITE(_rtk_speed_m_s)) ? _rtk_speed_m_s :
				    sqrtf(sliding_world(0) * sliding_world(0) + sliding_world(1) * sliding_world(1))) : NAN;
	_w = sliding_world_valid ? sliding_world(2) : NAN;
	_hdot = _w;

	// 两种水平源超时均走同一入口。恢复首帧虽已刷新 watchdog，但窗口尚未就绪时继续备用控制，
	// 禁止在预热期间短暂恢复“固定 Fx、pitch 控制 Fz”的旧映射；窗口就绪后原正常控制路径不变。
	if (state_timed_out || selected_depth_timed_out || (_state_timeout_active && !_sliding_ready)) {
		_state_timeout_active = true;
		StateTimeoutContext timeout_context{};
		timeout_context.now = now;
		timeout_context.state_sample_timestamp = state_sample_ts;
		timeout_context.depth_setpoint = depth_sp;
		timeout_context.alternative_speed = alternative_speed;
		timeout_context.armed = armed;
		timeout_context.in_stab = in_stab;
		timeout_context.rc_connected = is_rc_connected;
		timeout_context.motor_output_enabled = motor_output_enabled;
		timeout_context.depth_sample_accepted = timeout_depth_sample_accepted;
		handle_state_timeout(timeout_context, depth_mrac_debug);
		perf_end(_loop_perf);
		return;
	}

	_state_timeout_active = false;

// 把速度发布出去，控制分配会用到
	hydro_velocity_s hydro_velocity_msg{};
	hydro_velocity_msg.timestamp = now;

	if (PX4_ISFINITE(_u)) {
		hydro_velocity_msg.speed_squared = _u * _u;

	} else {
		// 估算器尚未产生有效速度时发布人工备用速度；消息字段要求 (m/s)^2。
		hydro_velocity_msg.speed_squared = alternative_speed * alternative_speed;
	}

	_hydro_velocity_pub.publish(hydro_velocity_msg);

// =====================
// 发布期望力
// =====================
	float depth_sp_view{NAN}; // 当前周期深度目标，m，NED 向下为正。
	float depth_view{NAN}; // 当前周期深度测量，m，NED 向下为正。
	float v_sp_view{NAN}; // 当前周期水平速度目标，m/s。
	float v_view{NAN}; // 当前周期水平速度模长测量，m/s。
	float depth_velocity_sp_view{NAN}; // 串级 PID 外环输出的垂向速度目标，m/s。
	float depth_velocity_view{NAN}; // 串级 PID 内环使用的垂向速度测量，m/s。
	float depth_mrac_baseline_view{NAN}; // 当前周期深度 MRAC 基线控制力 Fb_z，N。
	float speed_mrac_baseline_view{NAN}; // 当前周期速度 MRAC 基线控制力 Fb_x，N。

	_vehicle_angular_velocity_sub.update(&_vehicle_angular_velocity);
	_hydro_allocation_residual_sub.update(&_hydro_allocation_residual);  // 订阅残差
	_q = _vehicle_angular_velocity.xyz[1];  // 机体 y 轴角速度 q，单位 rad/s
	_h = _position_ned(2);  // 当前所选数据源给出的局部 NED Down，向下为正。

// 调试视图必须在本周期状态更新之后取值，避免日志中的深度测量固定落后控制器一个周期。
	depth_sp_view = depth_sp;
	depth_view = PX4_ISFINITE(_h) ? _h : 0.f;
	v_sp_view = v_sp;
	v_view = PX4_ISFINITE(_u) ? _u : 0.f;

	const bool direct_pid_state_valid = PX4_ISFINITE(_h)
					    && PX4_ISFINITE(_u); // 直接深度 PID 不消费垂向速度和 q。
	const bool cascaded_pid_state_valid = direct_pid_state_valid
					      && PX4_ISFINITE(_hdot); // 串级内环需要深度速度。
	const bool mrac_state_valid = cascaded_pid_state_valid && PX4_ISFINITE(_w)
				      && PX4_ISFINITE(_q); // MRAC 还需要 w/q 回归量。
	depth_mrac_debug.depth = PX4_ISFINITE(_h) ? _h : NAN;
	depth_mrac_debug.depth_velocity = PX4_ISFINITE(_hdot) ? _hdot : NAN;
	depth_mrac_debug.mrac_state_valid = mrac_state_valid;
	const bool control_state_valid = (_control_method == CONTROL_METHOD_PID) ? direct_pid_state_valid :
					 (_control_method == CONTROL_METHOD_CASCADED_PID) ? cascaded_pid_state_valid :
					 mrac_state_valid;
	bool mrac_updated_this_cycle{false}; ///< 标记本周期是否实际调用了两个 MRAC update()，决定是否保存已发布命令。

	if (armed && in_stab && control_state_valid) { // 只有解锁、自稳且状态有效时才运行控制器。
		const float depth = _h;
		const float nu_h = _hdot; // 与 depth 同向（向下为正）

		const float V_meas = _u; // 世界系水平速度模长，旋转不变量，不使用绝对 yaw。

		if ((_control_method == CONTROL_METHOD_PID) || (_control_method == CONTROL_METHOD_CASCADED_PID)) {

			_is_mrac_need_reset = true;
			_paired_depth_window.reset();
			_paired_depth_state_valid = false;

			if (_is_pid_need_reset) {
				// PID 首次 update() 会使用当前测量建立微分和时间基准。
				_depth_position_pid.reset();
				_depth_velocity_pid.reset();
				_speed_pid.reset();
				_is_pid_need_reset = false;
			}

			if (!motor_output_enabled) {
				// 电机关闭时只清除并冻结积分；P/D/前馈继续更新，保证舵机控制不中断。
				_depth_position_pid.resetIntegral();
				_depth_velocity_pid.resetIntegral();
				_speed_pid.resetIntegral();
			}

			// PID 独立使用 -HY_DP_PID_TRIM；HY_G_BAR 仍只服务于下方 DepthMRAC 路径。
			const float configured_depth_pid_trim = _param_hy_dp_pid_trim.get(); // QGC 配置的 PID 配平参数，单位 N。
			const float depth_trim = PX4_ISFINITE(configured_depth_pid_trim) ? -configured_depth_pid_trim : 0.f;

			if (_control_method == CONTROL_METHOD_CASCADED_PID) {
				// 串级外环把深度误差转换为向下为正的速度目标，内环再把速度误差转换为 Fz。
				const float depth_velocity_sp = _depth_position_pid.update(depth_sp, depth,
								_depth_position_pid_params, 0.f, motor_output_enabled,
								depth_sample_accepted_this_cycle, depth_sample_timestamp_this_cycle);
				_fz_sp = _depth_velocity_pid.update(depth_velocity_sp, nu_h, _depth_velocity_pid_params,
								    depth_trim, motor_output_enabled,
								    depth_velocity_updated_this_cycle, depth_sample_timestamp_this_cycle);
				depth_velocity_sp_view = depth_velocity_sp;
				depth_velocity_view = nu_h;

			} else {
				// 普通 PID 跳过垂向速度内环，深度位置 PID 直接生成机体 z 向期望力 Fz。
				_fz_sp = _depth_position_pid.update(depth_sp, depth, _depth_direct_pid_params, depth_trim,
								    motor_output_enabled, depth_sample_accepted_this_cycle,
								    depth_sample_timestamp_this_cycle);
			}

			_fx_sp = _speed_pid.update(v_sp, V_meas, _speed_pid_params, v_sp, motor_output_enabled,
						   speed_measurement_updated_this_cycle, state_sample_ts);

		} else if (!motor_output_enabled) {

			_is_pid_need_reset = true;
			// 电机门槛以下不调用 MRAC::update()：参考模型和自适应参数都保持不变。
			// 标记待复位，使下一次电机启动时用当时的测量值建立参考模型初值。
			_is_mrac_need_reset = true;
			_paired_depth_window.reset();
			_paired_depth_state_valid = false;
			_delta_fx = 0.f;
			_delta_fz = 0.f;
			_fx_sp = 0.f;
			_fz_sp = 0.f;

		} else {

			_is_pid_need_reset = true;
			const bool mrac_reset_this_cycle = _is_mrac_need_reset || motor_output_started;
			float depth_mrac_adaptation_dt{0.f}; // 仅新差分 GPS/动捕深度样本到达时非零，单位 s。
			float speed_mrac_adaptation_dt{0.f}; // 仅新 RMC/动捕速度样本到达时非零，单位 s。
			bool paired_depth_state_updated{false}; // 本物理样本是否生成了共同窗口中心处的位置和速度。

			if (mrac_reset_this_cycle) {
				// 电机启动后的首个有效周期用当前测量恢复参考模型和自适应参数初值。
				_depth_mrac.reset(depth, nu_h, _G_bar, _depth_adp_params.h_g1_initial,
						  _depth_adp_params.h_g3_initial);
				_speed_mrac.reset(_u);
				_paired_depth_window.reset();
				_paired_depth_state_valid = false;

				if (depth_sample_accepted_this_cycle) {
					// 复位后的 h_m 与同一帧实际深度成对入窗；窗口填满前深度自适应保持冻结。
					paired_depth_state_updated = update_paired_depth_state(depth_sample_this_cycle,
								     depth_sample_timestamp_this_cycle);
				}

				_is_mrac_need_reset = false;
				// 复位周期只建立物理样本时间基准，禁止用复位前的时间跨度积分新参数。
				_last_depth_mrac_adaptation_sample_timestamp = depth_sample_accepted_this_cycle ?
						depth_sample_timestamp_this_cycle : 0;
				_last_speed_mrac_adaptation_sample_timestamp = speed_measurement_updated_this_cycle ?
						state_sample_ts : 0;

			} else {
				if (depth_sample_accepted_this_cycle) {
					paired_depth_state_updated = update_paired_depth_state(depth_sample_this_cycle,
								     depth_sample_timestamp_this_cycle);

					if ((_last_depth_mrac_adaptation_sample_timestamp != 0)
					    && (depth_sample_timestamp_this_cycle > _last_depth_mrac_adaptation_sample_timestamp)) {
						const hrt_abstime depth_adaptation_interval_us = depth_sample_timestamp_this_cycle
								- _last_depth_mrac_adaptation_sample_timestamp;
						depth_mrac_adaptation_dt = static_cast<float>(depth_adaptation_interval_us) * 1e-6f;
					}

					_last_depth_mrac_adaptation_sample_timestamp = depth_sample_timestamp_this_cycle;
				}

				if (speed_measurement_updated_this_cycle) {

					if ((_last_speed_mrac_adaptation_sample_timestamp != 0)
					    && (state_sample_ts > _last_speed_mrac_adaptation_sample_timestamp)) {

						const hrt_abstime speed_adaptation_interval_us = state_sample_ts
								- _last_speed_mrac_adaptation_sample_timestamp;
						speed_mrac_adaptation_dt = static_cast<float>(speed_adaptation_interval_us) * 1e-6f;
					}

					// MRAC内部会拒绝超过100 ms的步长；无论是否拒绝，都以当前样本重建下一次积分时间基准。
					_last_speed_mrac_adaptation_sample_timestamp = state_sample_ts;
				}
			}

			float residual_fx_raw = 0.0f;
			float residual_fz_raw = 0.0f;
			// 先以本地上一条MRAC命令作为无反馈回退；有新鲜残差时再替换为分配器同消息携带的配对目标。
			float previous_fx_cmd = (!mrac_reset_this_cycle && PX4_ISFINITE(_last_fx_cmd)) ? _last_fx_cmd : 0.f;
			float previous_fz_cmd = (!mrac_reset_this_cycle && PX4_ISFINITE(_last_fz_cmd)) ? _last_fz_cmd : 0.f;

			// hydro_allocator 通过同一条消息回传raw residual及其配对目标；本地历史只用于无反馈回退。
			const bool residual_fresh = (_hydro_allocation_residual.timestamp > 0u)
						    && (now >= _hydro_allocation_residual.timestamp)
						    && ((now - _hydro_allocation_residual.timestamp) <= RESIDUAL_TIMEOUT_US);
			const bool allocation_feedback_enabled = residual_fresh
					&& !motor_output_state_changed
					&& !mrac_reset_this_cycle
					&& PX4_ISFINITE(_hydro_allocation_residual.residual_fx)
					&& PX4_ISFINITE(_hydro_allocation_residual.residual_fz)
					&& PX4_ISFINITE(_hydro_allocation_residual.command_fx)
					&& PX4_ISFINITE(_hydro_allocation_residual.command_fz)
					&& (_param_hy_res_disable.get() < 0.5f);
			depth_mrac_debug.allocation_feedback_enabled = allocation_feedback_enabled;

			if (allocation_feedback_enabled) {
				residual_fx_raw = _hydro_allocation_residual.residual_fx;
				residual_fz_raw = _hydro_allocation_residual.residual_fz;
				// 残差与分配器同消息携带的目标严格配对，不能用100 Hz位置控制器本地的上一条命令替代。
				previous_fx_cmd = _hydro_allocation_residual.command_fx;
				previous_fz_cmd = _hydro_allocation_residual.command_fz;
				_delta_fx = process_allocation_residual(residual_fx_raw, previous_fx_cmd,
									_speed_adp_params.v_residual_deadzone, _speed_adp_params.v_residual_max);
				_delta_fz = process_allocation_residual(residual_fz_raw, previous_fz_cmd,
									_depth_adp_params.h_residual_deadzone, _depth_adp_params.h_residual_max);

			} else {
				// residual 无效时只关闭 PCH 补偿；Lambda 仍使用本地保存的上一条命令。
				_delta_fx = 0.f;
				_delta_fz = 0.f;
			}

			float aligned_position_error{NAN};
			float aligned_velocity_error{NAN};
			const bool adaptation_error_valid = paired_depth_state_updated && depth_velocity_updated_this_cycle;

			if (adaptation_error_valid) {
				const PairedDepthWindow::State &paired_state = _paired_depth_window.state();
				aligned_position_error = paired_state.depth - paired_state.depth_reference;
				aligned_velocity_error = paired_state.velocity - paired_state.velocity_reference;
			}

			const float Fb_z = _depth_mrac.compute_baseline(depth, nu_h, depth_sp, _m, _depth_adp_params);
			_fz_sp = _depth_mrac.update(_u, _w, _q, depth, nu_h, Fb_z, depth_sp, _m, _G_bar,
						    _depth_adp_params, _fz_min, _fz_max, previous_fz_cmd, _delta_fz,
						    depth_mrac_adaptation_dt, aligned_position_error, aligned_velocity_error,
						    adaptation_error_valid);
			depth_mrac_baseline_view = Fb_z;
			depth_mrac_debug.adaptation_dt = depth_mrac_adaptation_dt;
			depth_mrac_debug.aligned_state_updated = paired_depth_state_updated;
			depth_mrac_debug.adaptation_error_valid = adaptation_error_valid;
			depth_mrac_debug.baseline_force = Fb_z;

			// QGC 源包含 aux6 目标偏移；速度目标选出后，PID/MRAC 和调试遥测共用同一数值。
			const float Fb_x = _speed_mrac.compute_baseline(V_meas, v_sp, _m, _speed_adp_params);
			_fx_sp = _speed_mrac.update(_u, _w, _q, Fb_x, v_sp, _m, _speed_adp_params,
						    _min_thrust, TOTAL_FORWARD_THRUST_FACTOR * _max_thrust, previous_fx_cmd, _delta_fx,
						    speed_mrac_adaptation_dt);
			speed_mrac_baseline_view = Fb_x;
			mrac_updated_this_cycle = true;
			depth_mrac_debug.mrac_active = true;
		}

	} else { // 未解锁、离开 STAB 或状态无效时禁止控制器保留历史状态。

		reset_controllers();
		_delta_fx = 0.f;
		_delta_fz = 0.f;

		if (!armed) {
			// 未解锁时不运行 PID/MRAC，期望力保持为零。
			_fx_sp = 0.f;
			_fz_sp = 0.f;

		} else {
			const float manual_fx = is_rc_connected ?
						_manual_thrust_fx_thr : 0.f; // RC 有效时使用固定备用 Fx 比例，不随油门位置变化。
			const float manual_fz = is_rc_connected && PX4_ISFINITE(_manual_control_setpoint.pitch) ?
						-_manual_control_setpoint.pitch *
						_manual_thrust_fz_thr : 0.f; // pitch 杆 [-1,1] 转成 [-thr,thr] 的手动 Fz 指令。
			// 解锁但闭环状态不可用时保留原有遥控备用力路径。
			_fx_sp = manual_fx * TOTAL_FORWARD_THRUST_FACTOR * _max_thrust;
			_fz_sp = manual_fz * _max_thrust; // 水翼舵机最大45度。
		}
	}

	vehicle_thrust_setpoint_s thrust_sp{};
	thrust_sp.timestamp = now;
	thrust_sp.timestamp_sample = (state_sample_ts != 0) ? state_sample_ts : now;
// hydro_thrust_setpoint 复用 vehicle_thrust_setpoint_s 结构体，但 xyz 单位是 N。
// 该 topic 只供自定义 hydro allocator 消费，不能接入 PX4 标准归一化 thrust 链。
// 在消息出口统一施加电池补偿，STAB、MANUAL和零输出共用同一规则。
	thrust_sp.xyz[0] = _fx_sp * _battery_scale;
	thrust_sp.xyz[1] = 0.f;
	thrust_sp.xyz[2] = _fz_sp * _battery_scale;

	if (mrac_updated_this_cycle) {
		// 只在 MRAC 实际运行后保存已发布命令，与 allocator 计算 residual 时看到的力保持一致。
		_last_fx_cmd = PX4_ISFINITE(thrust_sp.xyz[0]) ? thrust_sp.xyz[0] : 0.f;
		_last_fz_cmd = PX4_ISFINITE(thrust_sp.xyz[2]) ? thrust_sp.xyz[2] : 0.f;

	} else {
		// PID、手动备用力和无效状态均不属于 MRAC 历史，不能作为下一次 Lambda 回归量。
		_last_fx_cmd = 0.f;
		_last_fz_cmd = 0.f;
	}

	_hydro_thrust_sp_pub.publish(thrust_sp);
	depth_mrac_debug.force_command_unscaled = _fz_sp;
	depth_mrac_debug.force_command_published = thrust_sp.xyz[2];
	publish_depth_mrac_debug(depth_mrac_debug);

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

// HydroAttitudeControl 不消费 yaw_body；显式发布 NAN，禁止把绝对 yaw 带入后续计算。
	att_sp.yaw_body = NAN;
// Fx/Fz 通过 hydro_thrust_setpoint 单独发布，单位是 N；不要写入标准归一化 thrust_body。
	_attitude_sp_pub.publish(att_sp);

// 有效试验段以解锁、STAB、控制状态有效且电机开启为边界；专用话题仍按控制器 100 Hz 周期发布。
	const bool experiment_active = armed && in_stab && control_state_valid && motor_output_enabled;
	publish_experiment_data(now, sliding_world, attitude_euler, thrust_sp, v_sp_view, depth_sp_view,
				tilt_attitude_valid, experiment_active);

	/* debug_array 发布 */
	if (should_publish_debug_array(now)) {
		debug_array_s debug_msg{};
		debug_msg.timestamp = now;

		switch (_debug_array_type) {

		case DEBUG_ARRAY_TYPE_VELOCITY:
			debug_msg.id = DEBUG_ARRAY_TYPE_VELOCITY + 1;
			set_debug_array_name(debug_msg, "velocity");

			// data[0..2] : 滑窗世界系速度 vN/vE/vD，m/s。
			// data[3]    : 水平速度 sqrt(vN^2 + vE^2)，m/s；控制器实际速度输入。
			// data[4]    : 深度速度 vD，m/s，向下为正。
			// data[5]    : 滑窗 ready 标志，1=有效，0=无效。
			// data[6..8] : 当前所选数据源使用的局部位置 N/E/D，m。
			for (uint8_t axis = 0; axis < 3; axis++) {
				debug_msg.data[axis] = sliding_world(axis);
				debug_msg.data[axis + 6] = _position_ned(axis);
			}

			debug_msg.data[3] = _u;
			debug_msg.data[4] = _hdot;
			debug_msg.data[5] = _sliding_ready ? 1.f : 0.f;

			break;

		case DEBUG_TYPE_PID_CONTROL: {
				debug_msg.id = DEBUG_TYPE_PID_CONTROL + 1;
				set_debug_array_name(debug_msg, "pid_ctrl");

				// data[0..3]  : 深度目标(m)、测量(m)、PID 总 Fz(N)、深度位置 PID 积分项。
				// data[4..6]  : 串级垂向速度目标(m/s)、测量(m/s)、内环积分项(N)。
				// data[7..10] : 水平速度目标(m/s)、测量(m/s)、PID 总 Fx(N)、速度 PID 积分项(N)。
				// data[11]    : 电机输出允许标志；data[12]：PID 本周期实际运行标志。
				debug_msg.data[0] = depth_sp_view;
				debug_msg.data[1] = depth_view;
				debug_msg.data[2] = _fz_sp;
				debug_msg.data[3] = _depth_position_pid.get_iout(); //

				if (_control_method == CONTROL_METHOD_CASCADED_PID) {
					debug_msg.data[4] = depth_velocity_sp_view;
					debug_msg.data[5] = depth_velocity_view;
					debug_msg.data[6] = _depth_velocity_pid.get_iout();
				}

				debug_msg.data[7] = v_sp_view;
				debug_msg.data[8] = v_view;
				debug_msg.data[9] =  _fx_sp;
				debug_msg.data[10] = _speed_pid.get_iout();
				debug_msg.data[11] = motor_output_enabled ? 1.f : 0.f;
				debug_msg.data[12] = (armed && in_stab && control_state_valid
						      && ((_control_method == CONTROL_METHOD_PID)
							  || (_control_method == CONTROL_METHOD_CASCADED_PID))) ? 1.f : 0.f;

				break;
			}

		case DEBUG_TYPE_MRAC_CONTROL: {
				debug_msg.id = DEBUG_TYPE_MRAC_CONTROL + 1;
				set_debug_array_name(debug_msg, "mrac_ctrl");

				const matrix::Vector<float, 6> depth_adaptive = _depth_mrac.get_adaptive_parameters();
				const matrix::Vector<float, 6> speed_adaptive = _speed_mrac.get_adaptive_parameters();
				matrix::Vector<float, 6> depth_theta_dot{};
				matrix::Vector<float, 6> speed_theta_dot{};
				depth_theta_dot.setZero();
				speed_theta_dot.setZero();

				if (mrac_updated_this_cycle) {
					// MRAC运行时发布最近一个有效物理样本周期的导数；空采样控制周期不会清除此缓存。
					depth_theta_dot = _depth_mrac.get_theta_dot();
					speed_theta_dot = _speed_mrac.get_theta_dot();
				}

				// data[0..5]  : 深度目标(m)、实际(m)、参考模型(m)、基线输出(N)、总 Fz(N)、处理后残差(N)。
				// data[6..11] : 深度 [Lambda_hat, Theta_0, Theta_1, Theta_2, Theta_3, Theta_4]。
				debug_msg.data[0] = depth_sp_view;
				debug_msg.data[1] = depth_view;
				debug_msg.data[2] = _depth_mrac.get_reference_value();
				debug_msg.data[3] = depth_mrac_baseline_view ;
				debug_msg.data[4] = _fz_sp;
				debug_msg.data[5] = _delta_fz;

				for (uint8_t index = 0; index < 6; ++index) {
					debug_msg.data[6 + index] = depth_adaptive(index);
					debug_msg.data[12 + index] = depth_theta_dot(index);
				}

				debug_msg.data[18] = _depth_mrac.get_theta_norm();

				// data[12..17]: 深度最近有效样本的 [Lambda_dot, Theta_0_dot, ..., Theta_4_dot]；data[18]：深度 Theta 范数。
				// data[19..24]: 速度目标(m/s)、实际(m/s)、参考模型(m/s)、基线输出(N)、总 Fx(N)、处理后残差(N)。
				// data[25..30]: 速度 [Lambda_hat, Theta_0, Theta_1, Theta_2, Theta_3, Theta_4]。
				// data[31..36]: 速度最近有效样本的 [Lambda_dot, Theta_0_dot, ..., Theta_4_dot]；data[37]：速度 Theta 范数。
				debug_msg.data[19] = v_sp_view;
				debug_msg.data[20] = v_view;
				debug_msg.data[21] = _speed_mrac.get_reference_value();
				debug_msg.data[22] = speed_mrac_baseline_view;
				debug_msg.data[23] = _fx_sp ;
				debug_msg.data[24] = _delta_fx ;

				for (uint8_t index = 0; index < 6; ++index) {
					debug_msg.data[25 + index] = speed_adaptive(index);
					debug_msg.data[31 + index] = speed_theta_dot(index);
				}

				debug_msg.data[37] = _speed_mrac.get_theta_norm();

				break;
			}

		case DEBUG_ARRAY_TYPE_ACTUATOR:
			debug_msg.id = DEBUG_ARRAY_TYPE_ACTUATOR + 1;
			set_debug_array_name(debug_msg, "actuator");

			// data[6..7]  : 左右水下螺旋桨归一化输出
			// data[8..9]  : 左右水翼舵机归一化输出
			// data[10]    : 尾翼归一化输出

			// copy() 在 debug 发布时读取最新已发布样本；两个 topic 与本模块不同步，因此记录的是发布瞬间的最新控制分配结果。
			(void)_actuator_motors_sub.copy(&_actuator_motors);
			(void)_actuator_servos_sub.copy(&_actuator_servos);
			debug_msg.data[6] = _actuator_motors.control[0];   // 水下螺旋桨左
			debug_msg.data[7] = _actuator_motors.control[1];   // 水下螺旋桨右
			debug_msg.data[8] = _actuator_servos.control[3];   // 水翼舵机左
			debug_msg.data[9] = _actuator_servos.control[4];   // 水翼舵机右
			debug_msg.data[10] = _actuator_servos.control[2];  // 尾翼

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
