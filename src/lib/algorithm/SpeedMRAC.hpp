#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <cmath>

#include <lib/algorithm/DepthMRAC.hpp> // reuse MAVParams definition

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
	float v_PCH_gain{1.f};
	float v_pch_error_deadzone{0.1f};
	float v_large_residual_threshold{5.f};
	float v_adaptive_enable{1.f};
	float v_reset_on_ref_change{0.f};
	float freeze_adaptation_on_large_residual{1.f};
};

class SpeedMRAC
{
public:
	SpeedMRAC();
	~SpeedMRAC() = default;

	/**
	 * @brief 计算基线控制器输出 (Baseline Controller)
	 * @param V    当前实际合速度 (m/s)
	 * @param r_v  参考模型目标速度 (m/s)
	 * @param mav  物理参数结构体
	 * @param adp  自适应参数结构体
	 * @return     基线控制器输出推力 Fb (N)
	 */
	float compute_baseline(float V, float r_v, const MAVParams &mav, const AdpParams &adp) const;

	/**
	 * @brief 速度通道自适应控制主更新函数
	 * @param Fx_min 输出下限 (N)
	 * @param Fx_max 输出上限 (N)
	 */
	float update(float u, float w, float q, float Fb, float r_v, float dt,
		     const MAVParams &mav, const AdpParams &adp,
		     float Fx_min, float Fx_max, float Delta_Fx_pch = 0.0f);

	float get_xm() const { return _xm; }
	matrix::Vector<float, 6> get_theta_hat() const { return _theta_hat; }

private:
	bool _is_initialized;
	float _xm;
	matrix::Vector<float, 6> _theta_hat;
	float _vh_last{NAN};
};
