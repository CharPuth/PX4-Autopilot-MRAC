#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <cmath>

// ==========================================
// 结构体：传递物理和自适应参数
// ==========================================
struct MAVParams {
	float m{1.f};            // 潜艇等效质量 (kg)
	float G_bar{0.f};        // 净重力/配平重量 (N)
	float T_max{50.f};       // 最大推力 (如果需要)

	float rho{1000.f};
	float wing_kl{5.f};
	float alt_speed{1.f};
	float rt_max_thrust{30.f};
	float th_max_gain{2.f};
};

struct DepthAdpParams {
	float omega{2.f};   // 二阶参考模型自然频率
	float zeta{1.f};    // 二阶参考模型阻尼比
	matrix::Vector<float, 6> Gamma_diag; // 学习率矩阵对角元素 (6维)
	float h_Lambda_min{0.1f};   // 控制效能下界 (必须 > 0)
	float h_Lambda_max{10.f};   // 控制效能上界
	float h_Lambda_dot_max{1.f}; // Lambda 更新上限
	float h_Theta_max{100.f};   // 参数范数最大值 (投影圆半径)
	float h_Theta_dot_max{1.f}; // Theta 更新上限
	float h_err_deadzone{0.01f}; // 误差死区
	float h_residual_deadzone{0.f}; // 残差门控死区（当前使用 alloc.residual_deadzone）
	float h_residual_max{20.f}; // 残差幅值限幅
	float h_PCH_gain{1.f}; // PCH 增益
	float h_pch_error_deadzone{0.02f}; // PCH 门控死区
	float h_large_residual_threshold{5.f}; // 大残差冻结阈值
	float h_adaptive_enable{1.f}; // 自适应使能(0/1)
	float h_reset_on_ref_change{0.f}; // 参考变化时重置(0/1)
	float freeze_adaptation_on_large_residual{1.f}; // 大残差冻结(0/1)
};

// ==========================================
// 深度通道 MRAC 控制器类
// ==========================================
class DepthMRAC
{
public:
	DepthMRAC();
	~DepthMRAC() = default;

	/**
	 * @brief 计算基线控制器输出 (Baseline Controller)
	 * @param h    当前深度 (m)
	 * @param nu_h 当前深度变化率/垂向速度 (m/s)
	 * @param r_h  参考模型目标深度 (m)
	 * @param mav  物理参数
	 * @param adp  自适应参数
	 * @return     基线控制器输出推力 Fb (N)
	 */
	float compute_baseline(float h, float nu_h, float r_h,
			       const MAVParams &mav, const DepthAdpParams &adp) const;

	/**
	 * @brief 深度通道自适应控制主更新函数
	 * @param u    X轴速度 (m/s)
	 * @param w    Z轴速度 (m/s)
	 * @param q    俯仰角速率 (rad/s)
	 * @param h    实际深度 (m)
	 * @param nu_h 实际深度变化率 (m/s)
	 * @param Fb   基线控制器输出 (N)
	 * @param r_h  参考模型目标深度 (m)
	 * @param dt   控制周期 (s)
	 * @param Fz_min 输出下限 (N)
	 * @param Fz_max 输出上限 (N)
	 * @return     限幅后的最终 Z 轴推力指令 Fz_cmd
	 */
	float update(float u, float w, float q, float h, float nu_h, float Fb, float r_h, float dt,
		     const MAVParams &mav, const DepthAdpParams &adp,
		     float Fz_min, float Fz_max, float Delta_Fz_pch = 0.0f);

	// 获取内部状态供 uORB 日志记录
	matrix::Vector<float, 2> get_xm() const { return _xm; }
	matrix::Vector<float, 6> get_theta_hat() const { return _theta_hat; }

private:
	bool _is_initialized;
	// 持久化变量 (persistent)
	matrix::Vector<float, 6> _theta_hat;
	matrix::Vector<float, 2> _xm;  // 二维状态: [h_m; nu_h_m]
	float _r_h_last{NAN};
};
