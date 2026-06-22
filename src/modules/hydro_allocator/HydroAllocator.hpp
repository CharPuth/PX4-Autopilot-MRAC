/****************************************************************************
 *
 *   Copyright (c) 2018 PX4 Development Team. All rights reserved.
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

#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <px4_platform_common/module_params.h>
#include <uORB/Publication.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>

#include <uORB/topics/parameter_update.h>

#include <uORB/topics/vehicle_torque_setpoint.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_servos.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/debug_vect.h>
#include <uORB/topics/hydro_allocate_message.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/hydro_tilt_message.h>

#include <drivers/drv_hrt.h>

#include <lib/matrix/matrix/math.hpp>

using namespace time_literals;
using namespace matrix;

class HydroAllocator final : public ModuleBase<HydroAllocator>, public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	/**
	 * @brief 构造水下执行器控制分配模块。
	 *
	 * @usage 由 task_spawn() 创建模块实例时调用；负责初始化模块基类、工作队列和多实例参数句柄。
	 * @param 无。
	 * @return 无。
	 */
	HydroAllocator();

	/**
	 * @brief 析构水下执行器控制分配模块。
	 *
	 * @usage 模块退出或初始化失败释放实例时调用；负责释放性能计数器等资源。
	 * @param 无。
	 * @return 无。
	 */
	~HydroAllocator() override;

	/**
	 * @brief 创建并启动模块实例。
	 *
	 * @usage PX4 shell 执行 `hydro_allocator start` 时由 ModuleBase 调用。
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
	 * @return PX4_OK 或 PX4_ERROR，取决于命令处理结果。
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
	 * @brief 初始化模块订阅回调。
	 *
	 * @usage task_spawn() 创建实例后调用；注册 hydro_torque_setpoint 和 hydro_thrust_setpoint 回调。
	 * @param 无。
	 * @return true 表示初始化成功，false 表示回调注册失败。
	 */
	bool init();

private:
	/**
	 * @brief 控制分配主循环。
	 *
	 * @usage 由 PX4 work queue 调度执行；读取力/力矩设定、姿态和参数，求解左右推进器/水翼输出并发布。
	 * @param 无。
	 * @return 无。
	 */
	void Run() override;

	hrt_abstime _last_run{0}; ///< 上一次 Run() 控制循环时间戳，当前保留给后续周期计算或调试使用。

	struct NfParams {
		float KL;       ///< 水翼升力系数 HY_WING_KL 的缓存值。
		float v2;       ///< 水翼来流速度平方 V^2，用于计算动压 qbar = 0.5 * V^2。
		float alpha0;   ///< 当前机体俯仰角 theta，作为水翼基准入流角/迎角偏置，单位 rad。
		float Fx;       ///< 单侧优化目标纵向力，单位 N。
		float Fz;       ///< 单侧优化目标垂向力，单位 N。
		float Wx{1.0f}; ///< LM 优化中 Fx 残差的权重。
		float Wz{1.0f}; ///< LM 优化中 Fz 残差的权重。
	};
	NfParams _nf_params; ///< 当前单侧非线性优化器使用的参数缓存。

	/**
	 * @brief 计算单侧非线性优化残差。
	 *
	 * @usage optim() 每次迭代调用；输入当前执行器估计值，输出目标力和模型预测力之间的残差。
	 * @param x 单侧执行器变量，x(0) 为水翼角 gamma(rad)，x(1) 为推进器推力 T(N)。
	 * @param p 单侧优化参数，包含目标 Fx/Fz、速度平方、基准角和权重。
	 * @return 二维残差向量，分别对应 Fx 残差和 Fz 残差，单位 N。
	 */
	Vector2f func(Vector2f x, NfParams p);

	/**
	 * @brief 计算单侧残差函数对执行器变量的雅可比矩阵。
	 *
	 * @usage optim() 每次迭代调用；用于构造 LM 法的近似海森矩阵和梯度。
	 * @param x 单侧执行器变量，x(0) 为水翼角 gamma(rad)，x(1) 为推进器推力 T(N)。
	 * @param p 单侧优化参数，必须和 func() 使用同一组力模型参数。
	 * @return 2x2 雅可比矩阵，行对应 Fx/Fz 残差，列对应 gamma/T。
	 */
	SquareMatrix<float, 2> J_func(Vector2f x, NfParams p);

	/**
	 * @brief 用加权 Levenberg-Marquardt 方法求解单侧水翼角和推进器推力。
	 *
	 * @usage Run() 对左右两侧分别调用；函数会原地更新 x_array。
	 * @param x_array 输入/输出数组，x_array[0] 为 gamma(rad)，x_array[1] 为 T(N)。
	 * @param p 单侧优化参数，包含目标力、速度平方、基准角和残差权重。
	 * @return 无。
	 */
	void optim(float x_array[2], NfParams p);

	/**
	 * @brief 根据执行器变量计算单侧实际可实现的 Fx/Fz。
	 *
	 * @usage Run() 在 optim() 后调用，用于填充 hydro_allocate_message.thrust_xz_limited。
	 * @param gamma 水翼角，单位 rad。
	 * @param T 推进器推力，单位 N。
	 * @param alpha0 当前机体俯仰角/基准入流角，单位 rad。
	 * @param v2 来流速度平方 V^2。
	 * @param Fx 输出参数，返回单侧纵向力，单位 N。
	 * @param Fz 输出参数，返回单侧垂向力，单位 N。
	 * @return 无。
	 */
	void calc_side_force(float gamma, float T, float alpha0, float v2, float &Fx, float &Fz);

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s}; ///< 参数更新订阅，最多 1Hz 检查一次。

	uORB::SubscriptionCallbackWorkItem 	_hydro_torque_setpoint_sub{this, ORB_ID(hydro_torque_setpoint)}; ///< 期望力矩订阅，也是调度触发源。
	uORB::SubscriptionCallbackWorkItem 	_hydro_thrust_setpoint_sub{this, ORB_ID(hydro_thrust_setpoint)}; ///< 期望推力订阅，也是调度触发源。

	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)}; ///< 遥控器输入订阅，用于手动直通、ACRO 油门和 STAB 油门上限。
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)}; ///< 姿态订阅，用当前 pitch 角完成期望力坐标变换。
	uORB::Subscription _debug_vect_sub{ORB_ID(debug_vect)}; ///< 调试速度订阅；HY_SPEED_SELECT 启用时 z 字段作为 V^2。
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)}; ///< 飞行模式订阅，用于区分 AUTO_MISSION/MANUAL/ACRO/STAB 等分配策略。

	vehicle_torque_setpoint_s		_hydro_torque_setpoint_msg{0}; ///< 最近一次 hydro_torque_setpoint，单位 N*m。
	vehicle_thrust_setpoint_s		_hydro_thrust_setpoint_msg{0}; ///< 最近一次 hydro_thrust_setpoint，单位 N。

	vehicle_status_s			_vehicle_status{}; ///< 最近一次 vehicle_status 模式状态。

	manual_control_setpoint_s		_manual_control_setpoint{0}; ///< 最近一次遥控器杆量输入。
	vehicle_attitude_s			_vehicle_attitude{0}; ///< 最近一次机体姿态四元数。

	uORB::Publication<actuator_motors_s>	_hydro_motors_pub{ORB_ID(hydro_motors)}; ///< 左右水下推进器归一化输出发布器。
	uORB::Publication<actuator_servos_s>	_hydro_servos_pub{ORB_ID(hydro_servos)}; ///< 左右水翼舵机归一化输出发布器。
	uORB::Publication<hydro_allocate_message_s>	_hydro_allocate_message_pub{ORB_ID(hydro_allocate_message)}; ///< 分配中间量/调试消息发布器。
	uORB::Publication<hydro_tilt_message_s>	_hydro_tilt_message_pub{ORB_ID(hydro_tilt_message)}; ///< 倾转调试消息发布器。

	perf_counter_t _loop_perf; ///< Run() 执行耗时性能计数器。
	hrt_abstime _last_allocation_warn{0}; ///< 上一次分配矩阵奇异告警时间，用于限频打印。

	/**
	 * @brief 更新 PX4 参数和多实例水下执行器参数缓存。
	 *
	 * @usage Run() 每轮调用；当参数系统有更新或 force=true 时刷新 DEFINE_PARAMETERS，并读取 HY_RT/HY_SV/HY_VXRT/HY_VZRT 数组参数。
	 * @param force true 表示无论是否收到 parameter_update 都强制刷新 DEFINE_PARAMETERS。
	 * @return 无。
	 */
	void parameters_update(bool force = false);

	struct ParamHandles {
		param_t hy_rt_idx[2]; ///< HY_RT*_IDX 推进器输出通道参数句柄。
		param_t hy_sv_idx[2]; ///< HY_SV*_IDX 舵机输出通道参数句柄。
		param_t hy_vzrt_pit_r[2]; ///< HY_VZRT*_PIT_R 垂向力到 pitch 力臂参数句柄。
		param_t hy_vzrt_yaw_r[2]; ///< HY_VZRT*_YAW_R 垂向力到 yaw 力臂参数句柄。
		param_t hy_vzrt_rol_r[2]; ///< HY_VZRT*_ROL_R 垂向力到 roll 力臂参数句柄。
		param_t hy_vxrt_pit_r[2]; ///< HY_VXRT*_PIT_R 纵向力到 pitch 力臂参数句柄。
		param_t hy_vxrt_yaw_r[2]; ///< HY_VXRT*_YAW_R 纵向力到 yaw 力臂参数句柄。
		param_t hy_vxrt_rol_r[2]; ///< HY_VXRT*_ROL_R 纵向力到 roll 力臂参数句柄。
	};

	struct Params {
		int32_t hy_rt_idx[2]; ///< 左右推进器 actuator_motors 1-based 通道号。
		int32_t hy_sv_idx[2]; ///< 左右水翼舵机 actuator_servos 1-based 通道号。
		float hy_vzrt_pit_r[2]; ///< 垂向力产生 pitch 力矩的左右力臂。
		float hy_vzrt_yaw_r[2]; ///< 垂向力产生 yaw 力矩的左右力臂。
		float hy_vzrt_rol_r[2]; ///< 垂向力产生 roll 力矩的左右力臂。
		float hy_vxrt_pit_r[2]; ///< 纵向力产生 pitch 力矩的左右力臂。
		float hy_vxrt_yaw_r[2]; ///< 纵向力产生 yaw 力矩的左右力臂。
		float hy_vxrt_rol_r[2]; ///< 纵向力产生 roll 力矩的左右力臂。
	};

	ParamHandles _param_handles{}; ///< 多实例 HY_* 参数句柄集合。
	Params _params{}; ///< 多实例 HY_* 参数当前缓存值。

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::HY_ALT_SPEED>)
		_param_hy_alt_speed, ///< 替代来流速度，用于无实测速度时计算水翼动压。
		(ParamInt<px4::params::HY_SPEED_SELECT>)
		_param_hy_speed_select, ///< 速度源选择：0 使用 HY_ALT_SPEED，非 0 使用 debug_vect.z。
		(ParamFloat<px4::params::HY_RT_MAX_THRUST>)
		_param_hy_rt_max_thrust, ///< 单个推进器最大物理推力，单位 N。
		(ParamFloat<px4::params::HY_WING_KL>) _param_hy_wing_kl, ///< 水翼升力系数。
		(ParamFloat<px4::params::HY_WING_MAX_A>) _param_hy_wing_max_a, ///< 水翼最大偏角，单位 rad。
		(ParamFloat<px4::params::HY_TH_MAX_GAIN>) _param_hy_th_max_gain, ///< 阻力/推力模型中的最大增益项。

		(ParamFloat<px4::params::HY_FDW_CTA>) _param_hy_fdw_cta, ///< 折叠翼控制保留参数 A。
		(ParamFloat<px4::params::HY_FDW_CTB>) _param_hy_fdw_ctb, ///< 折叠翼控制保留参数 B。
		(ParamInt<px4::params::HY_FDW_IDX>) _param_hy_fdw_idx, ///< 折叠翼执行器通道保留参数。
		(ParamInt<px4::params::HY_FDW_AUX>) _param_hy_fdw_aux, ///< 折叠翼启用辅助通道保留参数。
		(ParamFloat<px4::params::HY_FDW_UPTHR>) _param_hy_fdw_upthr, ///< 折叠翼上阈值保留参数。
		(ParamFloat<px4::params::HY_FDW_DNTHR>) _param_hy_fdw_dnthr, ///< 折叠翼下阈值保留参数。
		(ParamFloat<px4::params::HY_FDW_AUXGAIN>) _param_hy_fdw_auxgain, ///< 折叠翼辅助通道缩放保留参数。

		(ParamInt<px4::params::HY_FOIL_AUX>) _param_hy_foil_aux, ///< 水翼/推进器输出启用辅助通道选择。
		(ParamFloat<px4::params::HY_FOIL_THR>) _param_hy_foil_thr, ///< 水翼/推进器输出启用阈值。
		(ParamFloat<px4::params::HY_FOIL_AUXGAIN>) _param_hy_foil_auxgain, ///< 水翼启用辅助通道缩放/反向增益。

		(ParamFloat<px4::params::HY_ALCT_MT_MAN>) _param_hy_alct_mt_man, ///< 手动/ACRO 推进器基础油门缩放。
		(ParamFloat<px4::params::HY_ALCT_SV_MAN>) _param_hy_alct_sv_man, ///< 手动/ACRO 舵机基础舵面缩放。
		(ParamFloat<px4::params::HY_ALCT_YAW_MAN>) _param_hy_alct_yaw_man, ///< yaw 差动到左右推进器差量的缩放。
		(ParamFloat<px4::params::HY_ALCT_ROL_MAN>) _param_hy_alct_rol_man, ///< roll 差动到左右舵机差量的缩放。

		(ParamInt<px4::params::HY_TILT_AUX>) _param_hy_tilt_aux, ///< 倾转输出启用辅助通道选择。
		(ParamFloat<px4::params::HY_TILT_THR>) _param_hy_tilt_thr, ///< 倾转输出启用阈值。
		(ParamFloat<px4::params::HY_TILT_AUXGAIN>) _param_hy_tilt_auxgain, ///< 倾转辅助通道缩放/反向增益。
		(ParamFloat<px4::params::HY_TILT_DIS>) _param_hy_tilt_dis, ///< 倾转机构距离/几何保留参数。
		(ParamInt<px4::params::HY_TILT_MODE>) _param_hy_tilt_mode, ///< 倾转控制模式保留参数。
		(ParamFloat<px4::params::HY_TILT_B>) _param_hy_tilt_b, ///< 倾转控制模型参数 B。
		(ParamFloat<px4::params::HY_TILT_K>) _param_hy_tilt_k, ///< 倾转控制模型参数 K。
		(ParamInt<px4::params::HY_TILT_IDX>) _param_hy_tilt_idx ///< 倾转执行器输出通道保留参数。
	)
};
