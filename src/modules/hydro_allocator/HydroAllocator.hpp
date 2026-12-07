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
#include <uORB/topics/hydro_fold_setpoint.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/hydro_allocation_residual.h>
#include <uORB/topics/hydro_velocity.h>
#include <uORB/topics/vehicle_status.h>

#include <drivers/drv_hrt.h>

#include <lib/algorithm/HydroMotorState.hpp>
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
	enum class AllocationMode : int32_t {
		Legacy = 0, ///< 现有的虚拟力闭式拆分加左右两侧二维 LM。
		Joint = 1,  ///< gamma1/T1/gamma2/T2 四维联合有约束 LM。
		Manual = 2 ///< 遥控器直接映射到水下执行器。
	};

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
		float v2;       ///< 水翼来流速度平方 V^2，用于计算动压 q = 0.5 * rho * V^2。
		float theta;   ///< 当前机体俯仰角 theta，作为水翼基准入流角/迎角偏置，单位 rad。
		float Fx;       ///< 单侧优化目标纵向力，单位 N。
		float Fz;       ///< 单侧优化目标垂向力，单位 N。
	};
	NfParams _nf_params{}; ///< 当前单侧非线性优化器使用的参数缓存；零初始化避免首次分配前存在未定义值。

	struct AutomaticAllocationInput {
		Vector4f target{}; ///< 联合目标 [模型坐标Fx, 模型坐标Fz, roll力矩L, yaw力矩N]。
		float theta{0.f}; ///< 当前机体俯仰角，单位 rad。
		float v2{0.f}; ///< 水翼来流速度平方，单位 (m/s)^2。
		float thrust_limit{0.f}; ///< 单推进器约束上限；电机关闭时为 0，启动后为 HY_THR_MAX*HY_MAX_THRUST，单位 N。
	};

	struct AutomaticAllocationResult {
		float gamma[2] {}; ///< 左右水翼物理偏角，单位 rad。
		float thrust[2] {}; ///< 左右推进器物理推力，单位 N。
		float residual_model_fx{0.f}; ///< 模型坐标系 Fx 残差，符号为 command-actual，单位 N。
		float residual_model_fz{0.f}; ///< 模型坐标系 Fz 残差，符号为 command-actual，单位 N。
	};

	/**
	 * @brief 计算单侧非线性优化残差。
	 *
	 * @usage optim() 每次迭代调用；输入当前执行器估计值，输出目标力和模型预测力之间的残差。
	 * @param x 单侧执行器变量，x(0) 为水翼角 gamma(rad)，x(1) 为推进器推力 T(N)。
	 * @param p 单侧优化参数，包含目标 Fx/Fz、速度平方和基准角。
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
	 * @brief 用 Levenberg-Marquardt 方法求解单侧水翼角和推进器推力。
	 *
	 * @usage allocate_legacy() 对左右两侧分别调用；函数会原地更新 x_array，并使用上一帧解热启动。
	 * @param x_array 输入/输出数组，x_array[0] 为 gamma(rad)，x_array[1] 为 T(N)。
	 * @param p 单侧优化参数，包含目标力、速度平方和基准角。
	 * @param thrust_limit 单推进器约束上限；电机关闭时为 0，启动后为 HY_THR_MAX*HY_MAX_THRUST，单位 N。
	 * @return 二维残差向量，residual(0)=目标Fx-实际Fx，residual(1)=目标Fz-实际Fz。
	 */
	Vector2f optim(float x_array[2], NfParams p, float thrust_limit);

	/**
	 * @brief 执行模式0的现有控制分配方法。
	 *
	 * @usage Run() 在 HY_ALLOCATE_MODE=0 时调用；保持原有闭式虚拟力拆分和左右两次二维 LM 的计算路径。
	 * @param input 自动分配公共输入，包含四轴目标、姿态、速度和推力上限。
	 * @return 左右水翼角、推进器推力以及模型坐标系 Fx/Fz 残差。
	 */
	AutomaticAllocationResult allocate_legacy(const AutomaticAllocationInput &input);

	/**
	 * @brief 执行模式1的四维联合有约束控制分配。
	 *
	 * @usage Run() 在 HY_ALLOCATE_MODE=1 时调用；联合求解 [gamma1,T1,gamma2,T2]，不调用模式0的二维 LM。
	 * @param input 自动分配公共输入，包含四轴目标、姿态、速度和当前推力上限。
	 * @return 左右水翼角、推进器推力以及模型坐标系 Fx/Fz 残差。
	 */
	AutomaticAllocationResult allocate_joint(const AutomaticAllocationInput &input);

	/**
	 * @brief 计算四维变量产生的 [Fx,Fz,L,N] 及其解析雅可比。
	 *
	 * @usage allocate_joint() 每次 LM 迭代调用；jacobian_output 为空时只计算实际输出。
	 * @param x 四维物理执行器变量 [gamma1,T1,gamma2,T2]。
	 * @param input 当前联合分配输入和模型工作点。
	 * @param output 输出参数，返回模型实际产生的 [Fx,Fz,L,N]。
	 * @param jacobian_output 可选输出参数，返回 actual output 对 x 的 4x4 雅可比。
	 * @return 无。
	 */
	void evaluate_joint_model(const Vector4f &x, const AutomaticAllocationInput &input, Vector4f &output,
				  SquareMatrix<float, 4> *jacobian_output);

	/**
	 * @brief 计算归一化联合残差及其解析雅可比。
	 *
	 * @usage allocate_joint() 构造 LM 代价、梯度和近似海森矩阵时调用。
	 * @param x 四维物理执行器变量 [gamma1,T1,gamma2,T2]。
	 * @param input 当前联合分配输入和模型工作点。
	 * @param residual_scale 各输出轴的物理归一化尺度 [N,N,Nm,Nm]。
	 * @param jacobian_residual 可选输出参数，返回 residual 对物理变量 x 的 4x4 雅可比。
	 * @return 归一化残差 (target-actual)/scale。
	 */
	Vector4f calculate_joint_residual(const Vector4f &x, const AutomaticAllocationInput &input,
					  const Vector4f &residual_scale, SquareMatrix<float, 4> *jacobian_residual);

	/**
	 * @brief 为四维联合求解构造非零、物理可解释的初值。
	 *
	 * @usage 第一次进入模式1或上一帧联合解失效时调用；先闭式拆分侧向 Fx/Fz，再转换为水翼角和推力初值。
	 * @param input 当前联合分配输入。
	 * @param wing_limit 当前允许的单侧水翼绝对角度上限，单位 rad。
	 * @return 受约束的物理初值 [gamma1,T1,gamma2,T2]。
	 */
	Vector4f initialize_joint_solution(const AutomaticAllocationInput &input, float wing_limit);

	/**
	 * @brief 将四维联合变量投影到当前执行器盒约束内。
	 *
	 * @usage 联合求解初始化和每次候选步计算后调用，保证评估点始终满足舵角和推力边界。
	 * @param x 输入/输出四维物理执行器变量 [gamma1,T1,gamma2,T2]。
	 * @param wing_limit 单侧水翼绝对角度上限，单位 rad。
	 * @param thrust_limit 单推进器推力上限，单位 N。
	 * @return 无。
	 */
	void constrain_joint_solution(Vector4f &x, float wing_limit, float thrust_limit);

	/**
	 * @brief 计算四轴联合残差的物理归一化尺度。
	 *
	 * @usage allocate_joint() 调用；避免 N 与 Nm 直接混入同一个平方和。
	 * @param input 当前联合分配输入；函数使用当前执行器力臂和最大推力估算各轴能力。
	 * @return [Fx,Fz,L,N] 对应的正数尺度，单位分别为 [N,N,Nm,Nm]。
	 */
	Vector4f calculate_joint_residual_scale(const AutomaticAllocationInput &input);

	/**
	 * @brief 根据 pitch 力矩目标和尾翼局部速度计算安全的归一化尾翼指令。
	 *
	 * @usage Run() 的自动分配路径调用；速度消息过期、速度低于门槛或模型参数无效时返回 Hydro 尾翼增量 0。
	 * @param pitch_torque_cmd 期望 pitch 力矩，单位 N*m。
	 * @param speed_squared 尾翼模型使用的局部速度平方，单位 (m/s)^2。
	 * @param velocity_timestamp hydro_velocity 消息发布时间，单位 us。
	 * @param now 当前系统时间，单位 us。
	 * @return actuator_servos 使用的归一化尾翼输出，范围 [-1,1]。
	 */
	float calculate_tail_servo(float pitch_torque_cmd, float speed_squared, hrt_abstime velocity_timestamp,
				   hrt_abstime now);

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

	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)}; ///< 遥控器输入订阅；直通模式生成执行器指令，自动模式用油门判断二值启停。
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)}; ///< 姿态订阅，用当前 pitch 角完成期望力坐标变换。
	uORB::Subscription _hydro_velocity_sub{ORB_ID(hydro_velocity)}; ///< hydro 速度订阅，speed_squared 作为水翼模型的 V^2。
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)}; ///< 飞行模式订阅；只有 STAB 和 MANUAL 允许产生执行器输出。

	vehicle_torque_setpoint_s		_hydro_torque_setpoint_msg{0}; ///< 最近一次 hydro_torque_setpoint，单位 N*m。
	vehicle_thrust_setpoint_s		_hydro_thrust_setpoint_msg{0}; ///< 最近一次 hydro_thrust_setpoint，单位 N。
	hydro_velocity_s			_hydro_velocity_msg{}; ///< 最近一次 hydro_velocity 速度估计，speed_squared 单位 (m/s)^2。

	vehicle_status_s			_vehicle_status{}; ///< 最近一次 vehicle_status 模式状态。

	manual_control_setpoint_s		_manual_control_setpoint{0}; ///< 最近一次遥控器杆量输入。
	vehicle_attitude_s			_vehicle_attitude{0}; ///< 最近一次机体姿态四元数。
	float _manual_wing_fold_output{0.f}; ///< 模式2机翼折叠位置，经独立输出函数映射到PF8。
	float _manual_hydrofoil_fold_output{0.f}; ///< 模式2水翼折叠位置，经独立输出函数映射到PF9。

	uORB::Publication<actuator_motors_s>	_hydro_motors_pub{ORB_ID(hydro_motors)}; ///< 左右水下推进器归一化输出发布器。
	uORB::Publication<actuator_servos_s>	_hydro_servos_pub{ORB_ID(hydro_servos)}; ///< Servo1~8归一化输出；模式2的Servo3/8为NaN，不分配。
	uORB::Publication<hydro_fold_setpoint_s> _hydro_fold_pub{ORB_ID(hydro_fold_setpoint)}; ///< PF8/PF9折叠舵机独立指令，不占用Servo3/8。
	uORB::Publication<hydro_allocation_residual_s>	_hydro_allocation_residual_pub{ORB_ID(hydro_allocation_residual)}; ///< Fx/Fz分配残差发布器，供hydro_pos_control消费。

	perf_counter_t _loop_perf; ///< Run() 执行耗时性能计数器。

	hrt_abstime _last_allocation_warn{0}; ///< 上一次分配矩阵奇异告警时间，用于限频打印。
	float _legacy_solution[2][2] {}; ///< 模式0上一帧左右单侧解 [gamma,T]，用于避免每周期从零冷启动。
	bool _legacy_solution_valid{false}; ///< true 表示 _legacy_solution 已按当前约束投影，可作为下一帧初值。
	Vector4f _joint_solution{}; ///< 模式1上一帧物理解 [gamma1,T1,gamma2,T2]，用于联合求解热启动。
	bool _joint_solution_valid{false}; ///< true 表示 _joint_solution 可作为下一帧联合求解初值。

	/**
	 * @brief 更新 PX4 参数和多实例水下执行器参数缓存。
	 *
	 * @usage Run() 每轮调用；当参数系统有更新或 force=true 时刷新 DEFINE_PARAMETERS，并读取当前分配实际使用的 HY_RT/HY_SV/HY_VXRT/HY_VZRT 数组参数。
	 * @param force true 表示无论是否收到 parameter_update 都强制刷新 DEFINE_PARAMETERS。
	 * @return 无。
	 */
	void parameters_update(bool force = false);

	struct ParamHandles {
		param_t hy_rt_idx[2]; ///< HY_RT*_IDX 推进器输出通道参数句柄。
		param_t hy_sv_idx[3]; ///< HY_SV*_IDX 舵机输出通道参数句柄。
		param_t hy_vzrt_rol_r[2]; ///< HY_VZRT*_ROL_R 垂向力到 roll 力臂参数句柄。
		param_t hy_vxrt_yaw_r[2]; ///< HY_VXRT*_YAW_R 纵向力到 yaw 力臂参数句柄。
	};

	struct Params {
		int32_t hy_rt_idx[2]; ///< 左右推进器 actuator_motors 1-based 通道号。
		int32_t hy_sv_idx[3]; ///< 左水翼、右水翼和尾翼舵机 actuator_servos 1-based 通道号。
		float hy_vzrt_rol_r[2]; ///< 垂向力产生 roll 力矩的左右力臂。
		float hy_vxrt_yaw_r[2]; ///< FRD带符号yaw力臂：索引0为左侧-y>0，索引1为右侧-y<0。(要乘以一个负号)
	};

	ParamHandles _param_handles{}; ///< 多实例 HY_* 参数句柄集合。
	Params _params{}; ///< 多实例 HY_* 参数当前缓存值。

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::HY_ALLOCATE_MODE>)
		_param_hy_allocate_mode, ///< 分配方式：0 现有分配，1 四维联合求解，2 遥控器直接映射。
		(ParamFloat<px4::params::HY_WING_FLD_SPD>)
		_param_hy_wing_fld_spd, ///< 模式2机翼折叠舵机每次更新的最大归一化增量。
		(ParamFloat<px4::params::HY_FOIL_FLD_SPD>)
		_param_hy_foil_fld_spd, ///< 模式2水翼折叠舵机每次更新的最大归一化增量。
		(ParamFloat<px4::params::HY_MAX_THRUST>) _param_hy_max_thrust, ///< 推进器最大推力，单位 N。
		(ParamFloat<px4::params::HY_THR_MAX>) _param_hy_thr_max, ///< 单推进器最大归一化油门，范围 [0,1]。
		(ParamFloat<px4::params::HY_WATER_RHO>)
		_param_hy_water_rho, ///< 水密度，单位 kg/m^3，用于水翼动压计算。
		(ParamFloat<px4::params::HY_WING_SQUARE>) _param_hy_wing_square, ///< 单个水翼的参考面积，单位 m^2。
		(ParamFloat<px4::params::HY_WING_MAX_A>) _param_hy_wing_max_a, ///< 水翼最大偏角，单位 rad。
		(ParamFloat<px4::params::HY_WING_LIM_A>) _param_hy_wing_lim_a, ///< 水翼偏角限幅，单位 rad。
		(ParamFloat<px4::params::HY_WING_KL>) _param_hy_wing_kl, ///< 水翼升力系数。
		(ParamFloat<px4::params::HY_WING_CD>) _param_hy_wing_cd, ///< 水翼水动力阻力模型中的常数项。
		(ParamFloat<px4::params::HY_WING_KD>) _param_hy_wing_kd, ///< 水翼阻力系数。

		(ParamFloat<px4::params::HY_TAIL_MAX_A>) _param_hy_tail_max_a, ///< 尾翼最大偏角，单位 rad。
		(ParamFloat<px4::params::HY_PIT_TQ2ACT>) _param_hy_pit_tq2act, ///< 尾翼 pitch 力矩效率系数。
		(ParamFloat<px4::params::HY_TAIL_V_MIN>)
		_param_hy_tail_v_min ///< 自动尾翼允许动作的最低流速，单位 m/s。
	)
};
