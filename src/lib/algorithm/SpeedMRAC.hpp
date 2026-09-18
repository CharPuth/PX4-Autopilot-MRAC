#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <drivers/drv_hrt.h>
#include <cmath>

struct AdpParams {
	float lambda{2.f};
	matrix::Vector<float, 6> Gamma_diag;
	float v_Lambda_min{0.1f};
	float v_Lambda_max{10.f};
	float v_Lambda_dot_max{1.f};
	float v_Theta_max{100.f};
	float v_Theta_dot_max{1.f}; // 五维 Theta 导数的范数上限。
	float v_err_deadzone{0.01f};
	float v_residual_deadzone{0.f};
	float v_residual_max{20.f};
	float v_large_residual_threshold{5.f};
	float v_adaptive_enable{1.f}; // 自适应控制使能；0 时只输出基准控制量且不更新参数。
	float freeze_adaptation_on_large_residual{1.f};
};

class SpeedMRAC
{
public:
	SpeedMRAC();
	~SpeedMRAC() = default;

	/**
	 * @brief 重置速度 MRAC 中会随时间演化的内部状态。
	 *
	 * @param V 当前合速度，单位 m/s，用于设置参考模型初值。
	 * @return 无。
	 * @usage 控制中断后的第一个有效控制周期调用，调用后可立即执行 update()。
	 *
	 * 只清理参考模型、自适应参数和时间基准，不修改外部传入的物理参数或控制器配置。
	 */
	void reset(float V);

	/**
	 * @brief 计算基线控制器输出 (Baseline Controller)
	 * @param V    当前实际合速度 (m/s)
	 * @param r_v  参考模型目标速度 (m/s)
	 * @param m    潜航器等效质量 (kg)
	 * @param adp  自适应参数结构体
	 * @return     基线控制器输出推力 Fb (N)
	 * @usage HydroPositionControl 在速度 MRAC 更新前调用，计算基线控制力。
	 */
	float compute_baseline(float V, float r_v, float m, const AdpParams &adp) const;

	/**
	 * @brief 速度通道自适应控制主更新函数
	 * @param u 机体系 X 轴速度，单位 m/s
	 * @param w 机体系 Z 轴速度，单位 m/s
	 * @param q 机体系俯仰角速度，单位 rad/s
	 * @param Fb 基线控制器输出，单位 N
	 * @param r_v 合速度参考值，单位 m/s
	 * @param m 潜航器等效质量 (kg)
	 * @param adp 速度通道自适应参数；v_adaptive_enable=0 时忽略 Lambda/Theta 并停止参数更新。
	 * @param Fx_min 输出下限 (N)
	 * @param Fx_max 输出上限 (N)
	 * @param Fx_cmd_prev 有残差反馈时为与 Delta_Fx 同一次分配的 Fx 目标；无反馈时为上一条已发布命令，单位 N。
	 * @param Delta_Fx 上一分配周期的 PCH 残差，符号为 command - effective，单位 N。
	 * @param adaptation_dt 新的有效动捕速度样本与上一有效样本的物理采样间隔，单位 s；传 0 时冻结自适应参数。
	 * @return 限幅后的最终 X 轴推力指令；关闭自适应时严格等于限幅后的 Fb。
	 * @usage HydroPositionControl 每个控制周期都调用以推进参考模型和生成命令；只有产生新的有效动捕速度时
	 *        才传入正的 adaptation_dt。刚复位时 Fx_cmd_prev 和 adaptation_dt 均传 0；residual 无效时仅将
	 *        Delta_Fx 传 0。
	 */
	float update(float u, float w, float q, float Fb, float r_v,
		     float m, const AdpParams &adp,
		     float Fx_min, float Fx_max, float Fx_cmd_prev, float Delta_Fx, float adaptation_dt);

	/**
	 * @brief 返回速度 MRAC 当前六维自适应参数估计值。
	 * @param 无。
	 * @return [_Lambda_hat, Theta_0, Theta_1, Theta_2, Theta_3, Theta_4]。
	 * @usage HydroPositionControl 生成 MRAC 调试遥测时读取。
	 */
	matrix::Vector<float, 6> get_adaptive_parameters() const { return _theta_hat; }

	/**
	 * @brief 返回速度 MRAC 最近一个有效物理样本周期实际用于积分的参数导数。
	 * @param 无。
	 * @return [Lambda_dot, Theta_0_dot, Theta_1_dot, Theta_2_dot, Theta_3_dot, Theta_4_dot]。
	 * @usage HydroPositionControl 生成低频 MRAC 调试遥测时读取；无新样本的控制周期保持最近值，
	 *        返回值已经过投影和变化率限幅，不代表每个100 Hz周期都发生了参数积分。
	 */
	matrix::Vector<float, 6> get_theta_dot() const { return _theta_dot; }

	/**
	 * @brief 返回速度 MRAC 五维 Theta 向量的欧氏范数。
	 * @param 无。
	 * @return [Theta_0, ..., Theta_4] 的范数，不包含 Lambda_hat。
	 * @usage 用于判断 HY_V_TMAX 投影边界是否限制自适应参数。
	 */
	float get_theta_norm() const;

	/**
	 * @brief 返回速度参考模型的当前状态。
	 * @param 无。
	 * @return 参考模型速度 V_m，单位 m/s。
	 * @usage HydroPositionControl 生成 MRAC 调试遥测时读取。
	 */
	float get_reference_value() const { return _xm; }

private:
	bool _is_initialized{false};   // 标记是否初始化
	float _dt{0.f};                ///< 两次控制器运行的时间间隔，单位 s；只用于100 Hz参考模型推进。
	hrt_abstime _last_time_us{0};  // 上次控制器运行的 HRT 时间戳(us)，用整数避免长时运行精度下降
	float _xm;
	matrix::Vector<float, 6> _theta_hat;
	matrix::Vector<float, 6>
	_theta_dot; // 最近一个有效物理样本周期投影和限幅后的实际参数导数，供低频遥测读取。
};
