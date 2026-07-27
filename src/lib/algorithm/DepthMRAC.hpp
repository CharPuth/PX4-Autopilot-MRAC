#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <drivers/drv_hrt.h>
#include <cmath>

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
	float h_large_residual_threshold{5.f}; // 大残差冻结阈值
	float h_adaptive_enable{1.f}; // 自适应使能(0/1)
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
	 * @brief 重置深度 MRAC 中会随时间演化的内部状态。
	 *
	 * @param h 当前深度，单位 m，用于设置参考模型位置初值。
	 * @param nu_h 当前深度变化率，单位 m/s，用于设置参考模型速度初值。
	 * @param r_h 当前深度参考值，单位 m，用于初始化参考值缓存。
	 * @param G_bar 净重力/配平重量，单位 N，用于设置常值不确定项初值。
	 * @return 无。
	 * @usage 控制中断后的第一个有效控制周期调用，调用后可立即执行 update()。
	 *
	 * 只清理参考模型、自适应参数、时间基准和参考值缓存，不修改外部传入的物理参数或控制器配置。
	 */
	void reset(float h, float nu_h, float r_h, float G_bar);

	/**
	 * @brief 计算基线控制器输出 (Baseline Controller)
	 * @param h    当前深度 (m)
	 * @param nu_h 当前深度变化率/垂向速度 (m/s)
	 * @param r_h  参考模型目标深度 (m)
	 * @param m    潜航器等效质量 (kg)
	 * @param adp  自适应参数
	 * @return     基线控制器输出推力 Fb (N)
	 * @usage HydroPositionControl 在深度 MRAC 更新前调用，计算基线控制力。
	 */
	float compute_baseline(float h, float nu_h, float r_h,
			       float m, const DepthAdpParams &adp) const;

	/**
	 * @brief 深度通道自适应控制主更新函数
	 * @param u    X轴速度 (m/s)
	 * @param w    Z轴速度 (m/s)
	 * @param q    俯仰角速率 (rad/s)
	 * @param h    实际深度 (m)
	 * @param nu_h 实际深度变化率 (m/s)
	 * @param Fb   基线控制器输出 (N)
	 * @param r_h  参考模型目标深度 (m)
	 * @param m 潜航器等效质量 (kg)
	 * @param G_bar 净重力/配平重量 (N)，内部重置时用于初始化常值不确定项。
	 * @param adp  深度通道自适应参数
	 * @param Fz_min 输出下限 (N)
	 * @param Fz_max 输出上限 (N)
	 * @param Delta_Fz 分配残差，符号为 command - actual，单位 N
	 * @return     限幅后的最终 Z 轴推力指令 Fz_cmd
	 * @usage HydroPositionControl 在状态有效时调用；函数内部维护参考模型和自适应参数。
	 */
	float update(float u, float w, float q, float h, float nu_h, float Fb, float r_h,
		     float m, float G_bar, const DepthAdpParams &adp,
		     float Fz_min, float Fz_max, float Delta_Fz = 0.0f);

private:
	bool _is_initialized{false};   // 标记是否初始化
	float _dt{0.f};                // 两次控制器运行的时间间隔(s)
	hrt_abstime _last_time_us{0};  // 上次控制器运行的 HRT 时间戳(us)，用整数避免长时运行精度下降
	// 持久化变量 (persistent)
	matrix::Vector<float, 6> _theta_hat;
	matrix::Vector<float, 2> _xm;  // 二维状态: [h_m; nu_h_m]
	float _r_h_last{NAN};
};
