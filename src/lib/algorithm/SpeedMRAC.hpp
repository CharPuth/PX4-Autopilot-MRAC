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
	float v_Theta_dot_max{1.f};
	float v_err_deadzone{0.01f};
	float v_residual_deadzone{0.f};
	float v_residual_max{20.f};
	float v_large_residual_threshold{5.f};
	float v_adaptive_enable{1.f};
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
	 * @param r_v 当前速度参考值，单位 m/s，用于初始化参考值缓存。
	 * @return 无。
	 * @usage 控制中断后的第一个有效控制周期调用，调用后可立即执行 update()。
	 *
	 * 只清理参考模型、自适应参数、时间基准和参考值缓存，不修改外部传入的物理参数或控制器配置。
	 */
	void reset(float V, float r_v);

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
	 * @param adp 速度通道自适应参数
	 * @param Fx_min 输出下限 (N)
	 * @param Fx_max 输出上限 (N)
	 * @param Delta_Fx 分配残差，符号为 command - actual，单位 N
	 * @return 限幅后的最终 X 轴推力指令
	 * @usage HydroPositionControl 在状态有效时调用；函数内部维护参考模型和自适应参数。
	 */
	float update(float u, float w, float q, float Fb, float r_v,
		     float m, const AdpParams &adp,
		     float Fx_min, float Fx_max, float Delta_Fx = 0.0f);

private:
	bool _is_initialized{false};   // 标记是否初始化
	float _dt{0.f};                // 两次控制器运行的时间间隔(s)
	hrt_abstime _last_time_us{0};  // 上次控制器运行的 HRT 时间戳(us)，用整数避免长时运行精度下降
	float _xm;
	matrix::Vector<float, 6> _theta_hat;
	float _vh_last{NAN};
};
