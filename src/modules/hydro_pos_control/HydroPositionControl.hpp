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
#include <lib/geo/geo.h>

#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>

#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_servos.h>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/debug_array.h>
#include <uORB/topics/debug_value.h>
#include <uORB/topics/hydro_mocap.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/rtk_gps.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/hydro_allocation_residual.h>
#include <uORB/topics/hydro_depth_mrac_debug.h>
#include <uORB/topics/hydro_experiment_data.h>
#include <uORB/topics/hydro_velocity.h>
#include <uORB/topics/depth_estimated.h>

#include <matrix/math.hpp>

#include <lib/algorithm/DepthMRAC.hpp>
#include <lib/algorithm/HydroMotorState.hpp>
#include <lib/algorithm/PairedDepthWindow.hpp>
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
	 * @brief 汇总一个控制周期中由 Run() 产生的深度 MRAC 调试状态。
	 *
	 * @usage Run() 初始化默认无效值并在对应处理阶段填充，最后交给 publish_depth_mrac_debug()。
	 */
	struct DepthMracDebugCycle {
		hrt_abstime timestamp{0}; ///< 本控制周期发布时刻，单位 us。
		hrt_abstime timestamp_sample{0}; ///< 最近接受的 HY_STATE_SRC 物理样本时刻，单位 us。
		float depth_setpoint{NAN}; ///< 本周期深度目标，NED 向下为正，单位 m。
		float depth{NAN}; ///< 本周期控制器深度状态，NED 向下为正，单位 m。
		float depth_velocity{NAN}; ///< 本周期控制器深度速度状态，向下为正，单位 m/s。
		float baseline_force{NAN}; ///< 本周期深度 MRAC 基线力，单位 N。
		float force_command_unscaled{NAN}; ///< 电池补偿前深度力指令，单位 N。
		float force_command_published{NAN}; ///< 实际发布的深度力指令，单位 N。
		float adaptation_dt{NAN}; ///< 送入深度自适应律的物理采样间隔，单位 s。
		bool mocap_sample_accepted{false}; ///< 本周期主位置样本是否接受；RTK 模式表示 N/E 两轴，动捕表示三轴。
		bool depth_sample_accepted{false}; ///< 本周期深度轴样本是否接受。
		bool velocity_updated{false}; ///< 本周期是否由新的深度物理样本更新垂向速度。
		bool aligned_state_updated{false}; ///< 本周期是否生成新的成对深度拟合状态。
		bool adaptation_error_valid{false}; ///< 本周期是否向深度 MRAC 提交同相位误差。
		bool allocation_feedback_enabled{false}; ///< 本周期是否使用新鲜分配残差。
		bool adaptive_control_enabled{false}; ///< 深度自适应控制参数是否开启。
		bool motor_output_enabled{false}; ///< 本周期电机输出门是否开启。
		bool mrac_state_valid{false}; ///< 本周期深度 MRAC 所需状态是否均有效。
		bool mrac_active{false}; ///< 本周期是否实际运行 MRAC。
	};

	/**
	 * @brief 汇总状态源超时处理所需的本周期输入，避免将超时逻辑拆散到正常控制路径。
	 *
	 * @usage Run() 检测到数据源超时或断流恢复滑窗尚未就绪时构造，交给 handle_state_timeout()。
	 */
	struct StateTimeoutContext {
		hrt_abstime now{0}; ///< 当前控制循环时间戳，单位 us。
		hrt_abstime state_sample_timestamp{0}; ///< 最近接受的水平状态物理采样时间戳，单位 us。
		float depth_setpoint{NAN}; ///< 本周期深度目标，NED Down 为正，单位 m。
		float alternative_speed{0.f}; ///< 状态源超时时发布给分配器的备用速度，单位 m/s。
		bool armed{false}; ///< 当前是否已经解锁。
		bool in_stab{false}; ///< 当前是否处于 STAB 模式。
		bool rc_connected{false}; ///< manual_control_setpoint 当前是否有效。
		bool motor_output_enabled{false}; ///< 遥控油门是否超过电机启停门限。
		bool depth_sample_accepted{false}; ///< 本周期独立深度计校验窗口是否接受了新的物理样本。
	};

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
	 * @brief 清除所有 PID 积分，并用当前测量重置 MRAC 参考模型和自适应参数。
	 * @param 无。
	 * @return 无。
	 * @usage 未解锁、离开 STAB、状态无效或 PID/MRAC 选择发生变化时调用。
	 */
	void reset_controllers();

	/**
	 * @brief 功能：清空当前运动数据源对应的原点、watchdog、速度滑窗和控制器状态。
	 * @param 无。
	 * @return 无。
	 * @usage HY_STATE_SRC 或 HY_GPS_DE_SRC 发生切换后在 Run() 中调用，禁止不同坐标原点和时间轴的样本混入同一估计窗口。
	 */
	void reset_state_source();

	/**
	 * @brief 独立处理状态源超时周期的深度 PID 或原手动力备用输出。
	 *
	 * @param context 本周期状态、遥控状态和目标值；深度计测量读取独立校验后的缓存。
	 * @param[in,out] depth_mrac_debug 本周期深度调试数据；函数填入力命令和深度样本状态后发布。
	 * @return 无；函数完成超时周期的力、姿态、速度和调试话题发布。
	 * @usage 仅由 Run() 的数据源超时/恢复预热分支调用；调用后立即结束本周期，不执行正常控制器。
	 */
	void handle_state_timeout(const StateTimeoutContext &context, DepthMracDebugCycle &depth_mrac_debug);

	/**
	 * @brief 功能：独立维护深度计样本的跳点校验历史，不改变正常控制路径的状态和控制器。
	 * @param now 当前控制循环时刻，单位 us。
	 * @return true 表示本周期接受了新的有效深度计样本；重复、跳点或非法样本返回 false。
	 * @usage 每个 Run() 在更新深度订阅后调用一次，保证进入超时分支时仍有连续的深度校验历史。
	 */
	bool update_timeout_depth_state(hrt_abstime now);

	/**
	 * @brief 用同一组已接受深度样本的时间轴拟合实际深度和接收周期参考深度。
	 *
	 * @param depth_sample 实际深度轴已经接受的深度样本，NED向下为正，单位m。
	 * @param sample_timestamp 当前所选状态源已接受位置样本的物理时间戳，单位 us。
	 * @return true 表示本样本在共同回归时间坐标上生成了两条有效位置和速度；false 表示仍在预热或输入无效。
	 * @usage 仅在 MRAC 运行且实际深度轴接受新样本时调用；返回 false 的样本周期冻结深度自适应参数。
	 */
	bool update_paired_depth_state(float depth_sample, hrt_abstime sample_timestamp);

	/**
	 * @brief 发布控制周期对齐的深度 MRAC 自适应诊断数据。
	 *
	 * @param cycle 本周期时刻、命令和有效性标志汇总。
	 * @return 无；结果通过 hydro_depth_mrac_debug 发布并由 logger 全频记录。
	 * @usage 正常控制路径和所选状态源超时路径各在返回前调用一次，保证日志连续显示冻结原因和有效性。
	 */
	void publish_depth_mrac_debug(const DepthMracDebugCycle &cycle);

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
	void publish_experiment_data(hrt_abstime now, const matrix::Vector3f &velocity_ned,
				     const matrix::Eulerf &attitude_euler,
				     const vehicle_thrust_setpoint_s &thrust_setpoint, float speed_setpoint, float depth_setpoint,
				     bool attitude_valid, bool experiment_active);

	/**
	 * @brief 判断本周期是否应发布 debug_array，并推进下一次发布截止时间。
	 *
	 * @param now 输入参数：当前控制周期时间戳，单位 us。
	 * @return true 表示本周期应发布；false 表示未到截止时间或 HY_DBG_RATE=0。
	 *
	 * @usage 正常控制和所选状态源超时两条 debug_array 路径在构造消息前调用，保证共用同一频率和停发规则。
	 */
	bool should_publish_debug_array(hrt_abstime now);

	// 动捕位置输入：由 MAVLink DEBUG_VECT(name="mocap_xyz") 的 x/y/z 专用转换而来。
	uORB::Subscription _hydro_mocap_sub{ORB_ID(hydro_mocap)};
	// 差分 GPS 输入：UART 独立解析 RMC/GGA/BESTNAVA，并按 RMC > GNGGA > BESTNAVA 逐字段择优。
	uORB::Subscription _rtk_gps_sub{ORB_ID(rtk_gps)};
	// 深度传感器输入： 由DepthEstimator提供。
	uORB::Subscription _depth_estimated_sub{ORB_ID(depth_estimated)};

	// 遥控器输入：周期 Run() 中轮询，未更新时沿用上一帧缓存。
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	// 电池状态：读取电压补偿比例，只用于缩放最终发布的物理期望力。
	uORB::Subscription _battery_status_sub{ORB_ID(battery_status)};

	// 额外传感：姿态只提取 roll/pitch 做深度杆臂补偿；角速度用于控制器。
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};               ///< 机体姿态；禁止使用其中的绝对 yaw。
	uORB::Subscription _vehicle_angular_velocity_sub{ORB_ID(vehicle_angular_velocity)}; ///< body FRD 角速度，取 pitch rate 给控制器
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};                  ///< 当前导航状态，用于只在自稳模式运行位置控制器
	uORB::Subscription _actuator_motors_sub{ORB_ID(actuator_motors)};                ///< 控制分配后的标准电机归一化输出，供 actuator debug_array 记录
	uORB::Subscription _actuator_servos_sub{ORB_ID(actuator_servos)};                ///< 控制分配后的标准舵机归一化输出，供 actuator debug_array 记录

	// 最新分配残差信号（用于PCH/MRAC残差反馈）
	uORB::Subscription _hydro_allocation_residual_sub{ORB_ID(hydro_allocation_residual)};

	// 参数更新
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	// 任务1：发布水下姿态目标值
	uORB::Publication<vehicle_attitude_setpoint_s> _attitude_sp_pub{ORB_ID(hydro_attitude_setpoint)};

	// 任务2/3：发布期望力（用于后续控制分配）
	uORB::Publication<vehicle_thrust_setpoint_s> _hydro_thrust_sp_pub{ORB_ID(hydro_thrust_setpoint)};
	uORB::Publication<hydro_velocity_s> _hydro_velocity_pub{ORB_ID(hydro_velocity)}; ///< 发布 hydro 速度估计，供分配器计算水翼动压
	uORB::Publication<hydro_depth_mrac_debug_s> _hydro_depth_mrac_debug_pub{ORB_ID(hydro_depth_mrac_debug)}; ///< 发布 100 Hz 深度 MRAC 自适应诊断数据。
	uORB::Publication<hydro_experiment_data_s> _hydro_experiment_data_pub{ORB_ID(hydro_experiment_data)}; ///< 发布 100 Hz 论文试验曲线数据。
	uORB::Publication<debug_array_s> _velocity_debug_array_pub{ORB_ID(debug_array)}; ///< 发布滑窗世界系速度和无 yaw 的速度派生量。

	// 订阅缓存
	manual_control_setpoint_s _manual_control_setpoint{};       ///< 遥控器输入缓存
	vehicle_attitude_s _vehicle_attitude{};                     ///< 姿态消息缓存，四元数表示 body 到世界系
	vehicle_angular_velocity_s _vehicle_angular_velocity{};     ///< 角速度消息缓存，单位 rad/s
	hydro_mocap_s _hydro_mocap{};                               ///< 未经 MAVROS ENU->NED 转换的 Motive x/y/z 动捕缓存，单位 m。
	rtk_gps_s _rtk_gps{};                                       ///< UART 发布的差分 GPS 经纬度、高度、NED 速度及有效性缓存。
	depth_estimated_s _hydro_depth{};                          ///< 深度传感器缓存，单位 m。
	vehicle_status_s _vehicle_status{};                         ///< 车辆模式状态缓存
	actuator_motors_s _actuator_motors{};                       ///< 最近发布的标准电机控制量缓存，control 范围 [-1, 1]
	actuator_servos_s _actuator_servos{};                       ///< 最近发布的标准舵机控制量缓存，control 范围 [-1, 1]
	hydro_allocation_residual_s _hydro_allocation_residual{};   ///< 控制分配残差缓存，符号约定由allocator发布端定义
	matrix::Vector3f _position_ned{NAN, NAN, NAN};               ///< 当前所选数据源转换后的局部 NED 位置，单位 m。
	matrix::Vector3f _mocap_lever_arm_body{-0.05f, 0.f, 0.30f}; ///< 刚体原点到深度控制参考点的 Body FRD 杆臂，单位 m。
	MapProjection _rtk_map_projection{};                         ///< 把 WGS84 差分 GPS 经纬度投影到首个有效样本定义的局部 N/E。
	double _rtk_reference_altitude_msl_m{NAN};                   ///< GPS 模式局部 Down=0 对应的首帧 MSL 高度，单位 m。
	float _rtk_speed_m_s{NAN};                                  ///< 最近被位置滑窗接受的 GPS 水平地速模长，单位 m/s。
	matrix::Vector2f _rtk_velocity_ne{NAN, NAN};                 ///< 最近被位置滑窗接受的 GPS North/East 地速，单位 m/s。
	float _rtk_velocity_down_m_s{NAN};                           ///< 最近被位置滑窗接受的 BESTNAVA NED Down 垂速，单位 m/s。

	// 估计/派生状态（自适应控制可能用到）
	float _u{NAN};       ///< 不使用 yaw 的 NED 水平速度模长，单位 m/s；作为前向速度代理。
	float _w{NAN};       ///< 不使用 yaw 的 NED 垂向速度，向下为正，单位 m/s；作为 body-z 速度代理。
	float _hdot{NAN};    // depth rate (depth positive down)
	float _h{NAN};       // depth estimate (positive down)
	float _q{NAN};       // body-y pitch rate (rad/s)

	VelocityCalc _velocity_calc{};                        ///< 实际 NED 位置的逐轴滑动窗口速度估计器；RTK 模式允许 N/E/D 使用独立时间戳。
	VelocityCalc _timeout_depth_velocity_calc{};          ///< 仅使用 D 轴的独立深度计跳点校验窗口；不与动捕零点或恢复中的正常滑窗混用。
	float _timeout_depth{NAN};                            ///< 独立校验后最近接受的深度计深度，NED 向下为正，单位 m。
	uint8_t _timeout_depth_type{depth_estimated_s::DEPTH_TYPE_NUM}; ///< 独立深度窗口的传感器类型；类型改变时必须重建基准。
	PairedDepthWindow _paired_depth_window{};              ///< 实际/参考深度共用时间戳的标量窗口，生成同相位位置和速度误差。
	VelocityCalc::Params _velocity_calc_params{};         ///< 从 QGC 参数缓存后的滑动窗口参数。
	bool _sliding_ready{false}; // 滑动窗口是否开始输出有效数据。
	bool _paired_depth_state_valid{false}; ///< 成对深度窗口是否已经产生过有效状态；复位或重新预热时为 false。
	bool _experiment_range_tracking_active{false}; ///< 当前是否正在累计一个有效试验段的横向范围指标。
	float _experiment_lateral_position_initial{NAN}; ///< 当前试验段起点 y0，即 NED East 位置，单位 m。
	float _experiment_max_lateral_velocity{NAN}; ///< 当前试验段累计的最大横向速度绝对值，单位 m/s。
	float _experiment_max_lateral_drift{NAN}; ///< 当前试验段累计的 max|y-y0|，单位 m。

	// 控制器状态
	hrt_abstime _next_debug_array_pub{0}; ///< 下一次 debug_array 发布截止时间，单位 us；0 表示等待初始化调度。
	int32_t _debug_array_type{0}; ///< QGC 参数选择：0=velocity，1=PID，2=residual，3=actuator，4=MRAC。
	int32_t _debug_array_rate_hz{2}; ///< debug_array 整数发送频率，单位 Hz；0 表示完全停发。

	DEV_TIMER_t _state_update_timer{};                   ///< 所选水平运动数据源 watchdog；仅由新鲜且有效的主状态样本重启。
	DEV_TIMER_t _depth_update_timer{};                   ///< RTK 模式所选深度源 watchdog；由独立的新鲜有效深度样本重启。
	hrt_abstime _last_state_sample_timestamp{0};         ///< 最近接受的所选数据源物理采样时间戳，防止重复发布刷新估计器。
	hrt_abstime _last_depth_sample_timestamp{0};         ///< 最近接收的所选深度源物理采样时间戳；GPS 高度与深度计共用去重入口。
	hrt_abstime _last_depth_mrac_adaptation_sample_timestamp{0}; ///< 深度 MRAC 最近高度物理样本时间戳，单位 us。
	hrt_abstime _last_speed_mrac_adaptation_sample_timestamp{0}; ///< 速度 MRAC 最近水平速度样本时间戳，单位 us。

	perf_counter_t _loop_perf{nullptr};

	// STAB force controllers (library)
	DepthMRAC _depth_mrac{};
	SpeedMRAC _speed_mrac{};
	SimplePID _timeout_depth_pid{}; ///< 水平状态超时时使用的独立直接深度 PID，复用正常直接 PID 参数但不共享积分状态。
	SimplePID _depth_position_pid{}; ///< 深度位置 PID：普通 PID 模式输出 Fz，串级 PID 模式输出垂向速度目标。
	SimplePID _depth_velocity_pid{}; ///< 深度串级内环 PID：垂向速度误差转换为机体 z 向期望力 Fz。
	SimplePID _speed_pid{}; ///< 合速度通道 PID，输出为机体 x 向期望力 Fx。
	SimplePIDParams _depth_position_pid_params{}; ///< 串级 PID 模式的深度外环参数和垂向速度目标限制。
	SimplePIDParams _depth_direct_pid_params{}; ///< 普通 PID 模式的深度 PID 参数和 Fz 限制。
	SimplePIDParams _depth_velocity_pid_params{}; ///< QGC 配置的深度速度内环 PID 参数和 Fz 限制。
	SimplePIDParams _speed_pid_params{}; ///< QGC 配置的合速度 PID 参数和 Fx 限制。

	bool _is_pid_need_reset{false}; ///< 下一个有效 STAB 周期是否需要重置PID控制器。
	bool _is_mrac_need_reset{false}; ///< 下一个有效 STAB 周期是否需要重置MRAC控制器。
	bool _state_timeout_active{false}; ///< 已进入断流备用控制，直到所选正常速度滑窗恢复就绪才退出，避免预热期间切换摇杆通道。
	hrt_abstime _last_timeout_depth_pid_run{0}; ///< 超时深度 PID 上一次运行时刻，单位 us；用于识别新的超时控制时段。
	hrt_abstime _last_timeout_depth_sample_timestamp{0}; ///< 超时分支最近处理的深度计样本时刻，单位 us；防止缓存样本重复触发跳点检查。
	hrt_abstime _last_timeout_depth_accepted_timestamp{0}; ///< 超时分支最近接受的深度计样本时刻，单位 us；与 PID 测量和输出时间戳配对。
	bool _motor_output_enabled_last{false}; ///< 上一控制周期的电机允许状态，用于检测启停边沿并重置 MRAC。
	float _last_fx_cmd{0.f}; ///< 上一 MRAC 周期实际发布给 HydroAllocator 的 Fx 命令，已包含电池补偿，单位 N。
	float _last_fz_cmd{0.f}; ///< 上一 MRAC 周期实际发布给 HydroAllocator 的 Fz 命令，已包含电池补偿，单位 N。
	bool _adaptive_control_enabled{true}; ///< HY_ADAPT_EN 缓存；false 时 MRAC 仅输出基准控制量且不更新自适应参数。
	int32_t _control_method{0}; ///< STAB 控制器选择：0=PID，1=MRAC，2=串级 PID。
	int32_t _speed_setpoint_source{0}; ///< 速度目标来源：0=HY_SPEED_SP，1=遥控器油门杆。
	int32_t _state_source{0}; ///< 位置/速度数据源：0=动捕，1=UART 差分 GPS。
	bool _state_source_reset_pending{false}; ///< 参数切换后等待 Run() 清空旧源坐标原点、滑窗和控制器状态。
	int32_t _gps_de_source{0}; ///< 正常 GPS 模式的深度来源：0=深度计，1=GPS；任一水平源超时后，0 允许独立深度计备用 PID。
	bool _gps_de_source_reset_pending{false}; ///< 参数切换后等待 Run() 清空旧源坐标原点、滑窗和控制器状态。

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
	float _rc_speed_setpoint_max{2.f}; ///< 油门杆最高位置对应的水平速度目标，单位 m/s。
	float _battery_scale{1.0f}; ///< 最近一次有效的 battery_status.scale，仅用于期望力电压补偿。

	DEFINE_PARAMETERS(
		// 电池电压补偿开关；只影响 hydro_thrust_setpoint，不影响姿态目标。
		(ParamBool<px4::params::HY_BAT_SCALE_EN>) _param_hy_bat_scale_en,

		// 深度目标(QGC)
		(ParamFloat<px4::params::HY_DEPTH_SP>) _param_hy_depth_sp,
		(ParamFloat<px4::params::HY_SPEED_SP>) _param_hy_speed_sp, ///< QGC 配置的合速度目标，单位 m/s。
		(ParamFloat<px4::params::HY_D_SP_INC>) _param_hy_d_sp_inc, ///< aux5 深度目标偏移量，单位 m。
		(ParamFloat<px4::params::HY_V_SP_INC>) _param_hy_v_sp_inc, ///< aux6 速度目标偏移量，单位 m/s。
		(ParamInt<px4::params::HY_V_SP_SRC>) _param_hy_v_sp_src,
		(ParamFloat<px4::params::HY_V_SP_MAX>) _param_hy_v_sp_max,
		(ParamFloat<px4::params::HY_ALT_SPEED>)_param_hy_alt_speed, ///< 备用速度，单位 m/s。
		(ParamInt<px4::params::HY_STATE_SRC>) _param_hy_state_src,
		(ParamInt<px4::params::HY_GPS_DE_SRC>) _param_hy_gps_de_src,
		(ParamInt<px4::params::HY_CTRL_METHOD>) _param_hy_ctrl_method,
		(ParamBool<px4::params::HY_ADAPT_EN>) _param_hy_adapt_en,
		(ParamInt<px4::params::HY_DBG_TYPE>) _param_hy_dbg_type,
		(ParamInt<px4::params::HY_DBG_RATE>) _param_hy_dbg_rate,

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
		(ParamFloat<px4::params::HY_DP_PID_TRIM>)
		_param_hy_dp_pid_trim, ///< 深度 PID 独立配平输入，传入 SimplePID 前取负，单位 N。
		(ParamFloat<px4::params::HY_DP_VEL_LIM>) _param_hy_dp_vel_lim,

		// ========= PID: depth-velocity inner loop =========
		(ParamFloat<px4::params::HY_DV_PID_P>) _param_hy_dv_pid_p,
		(ParamFloat<px4::params::HY_DV_PID_I>) _param_hy_dv_pid_i,
		(ParamFloat<px4::params::HY_DV_PID_D>) _param_hy_dv_pid_d,
		(ParamFloat<px4::params::HY_DV_PID_FF>) _param_hy_dv_pid_ff,
		(ParamFloat<px4::params::HY_DV_PID_IMAX>) _param_hy_dv_pid_imax,
		(ParamFloat<px4::params::HY_DV_PID_DB>) _param_hy_dv_pid_db,

		(ParamInt<px4::params::HY_VEL_WIN>) _param_hy_vel_win,
		(ParamFloat<px4::params::HY_POS_JMP_GATE>) _param_hy_pos_jmp_gate,
		(ParamFloat<px4::params::HY_MOC_LEV_X>) _param_hy_moc_lev_x,
		(ParamFloat<px4::params::HY_MOC_LEV_Y>) _param_hy_moc_lev_y,
		(ParamFloat<px4::params::HY_MOC_LEV_Z>) _param_hy_moc_lev_z,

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
		(ParamFloat<px4::params::HY_D_QV>) _param_hy_d_qv,
		(ParamFloat<px4::params::HY_D_LMIN>) _param_hy_d_lmin,
		(ParamFloat<px4::params::HY_D_LDOT_MAX>) _param_hy_d_ldot_max,
		(ParamFloat<px4::params::HY_D_TMAX>) _param_hy_d_tmax,
		(ParamFloat<px4::params::HY_D_TDOT_MAX>) _param_hy_d_tdot_max,
		(ParamFloat<px4::params::HY_D_G0>) _param_hy_d_g0,
		(ParamFloat<px4::params::HY_D_G1>) _param_hy_d_g1,
		(ParamFloat<px4::params::HY_D_G1_INITIAL>) _param_hy_d_g1_initial,
		(ParamFloat<px4::params::HY_D_G2>) _param_hy_d_g2,
		(ParamFloat<px4::params::HY_D_G3>) _param_hy_d_g3,
		(ParamFloat<px4::params::HY_D_G3_INITIAL>) _param_hy_d_g3_initial,
		(ParamFloat<px4::params::HY_D_G4>) _param_hy_d_g4,
		(ParamFloat<px4::params::HY_D_G5>) _param_hy_d_g5,

		// ========= MRAC: speed adaptive params =========
		(ParamFloat<px4::params::HY_V_LAMBDA>) _param_hy_v_lambda,
		(ParamFloat<px4::params::HY_V_LMIN>) _param_hy_v_lmin,
		(ParamFloat<px4::params::HY_V_LDOT_MAX>) _param_hy_v_ldot_max,
		(ParamFloat<px4::params::HY_V_TMAX>) _param_hy_v_tmax,
		(ParamFloat<px4::params::HY_V_TDOT_MAX>) _param_hy_v_tdot_max,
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
