#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>
#include <drivers/drv_hrt.h>
#include <cmath>

struct DepthAdpParams {
	float omega{2.f};   // 二阶参考模型自然频率
	float zeta{1.f};    // 二阶参考模型阻尼比
	float h_q_velocity{1.f}; // Lyapunov Q=diag(1,q_v) 的速度误差权重；1保持原有Q=I。
	matrix::Vector<float, 6> Gamma_diag; // 学习率矩阵对角元素 (6维)
	float h_g1_initial{0.12f}; // HY_D_G1对应的线性垂向速度系数Theta_0初值，单位N*s/m。
	float h_g3_initial{-0.5f}; // HY_D_G3对应的二次前向速度系数Theta_2初值，单位N/(m/s)^2。
	float h_Lambda_min{0.1f};   // 控制效能下界 (必须 > 0)
	float h_Lambda_max{10.f};   // 控制效能上界
	float h_Lambda_dot_max{1.f}; // Lambda 更新上限
	float h_Theta_max{100.f};   // 参数范数最大值 (投影圆半径)
	float h_Theta_dot_max{1.f}; // 五维 Theta 导数的范数上限
	float h_err_deadzone{0.01f}; // 误差死区
	float h_residual_deadzone{0.f}; // 残差门控死区（当前使用 alloc.residual_deadzone）
	float h_residual_max{20.f}; // 残差幅值限幅
	float h_large_residual_threshold{5.f}; // 大残差冻结阈值
	float h_adaptive_enable{1.f}; // 自适应控制使能；0 时只输出基准控制量且不更新参数。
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
	 * @param G_bar 净重力/配平重量，单位 N，用于设置常值不确定项初值。
	 * @param g1_initial HY_D_G1对应的线性垂向速度系数Theta_0初值，单位N*s/m。
	 * @param g3_initial HY_D_G3对应的二次前向速度系数Theta_2初值，单位N/(m/s)^2。
	 * @return 无。
	 * @usage 控制中断后的第一个有效控制周期调用，调用后可立即执行 update()。
	 *
	 * 只清理参考模型、自适应参数和时间基准，不修改外部传入的物理参数或控制器配置。
	 */
	void reset(float h, float nu_h, float G_bar, float g1_initial, float g3_initial);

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
	 * @param adp  深度通道自适应参数；h_adaptive_enable=0 时忽略 Lambda/Theta 并停止参数更新。
	 * @param Fz_min 输出下限 (N)
	 * @param Fz_max 输出上限 (N)
	 * @param Fz_cmd_prev 有残差反馈时为与 Delta_Fz 同一次分配的 Fz 目标；无反馈时为上一条已发布命令，单位 N。
	 * @param Delta_Fz 上一分配周期的 PCH 残差，符号为 command - effective，单位 N。
	 * @param adaptation_dt 新的有效动捕速度样本与上一有效样本的物理采样间隔，单位 s；传 0 时冻结自适应参数。
	 * @param h_error_adaptation 成对滑窗平均时间坐标上的实际深度减参考模型深度误差，单位 m。
	 * @param nu_h_error_adaptation 成对滑窗平均时间坐标上的实际深度速度减参考模型深度速度误差，单位 m/s。
	 * @param adaptation_error_valid true 表示两个同相位误差在本物理样本周期均有效；false 时冻结深度参数更新。
	 * @return     限幅后的最终 Z 轴推力指令；关闭自适应时严格等于限幅后的 Fb。
	 * @usage HydroPositionControl 每个控制周期都调用以推进参考模型和生成命令；只有产生新的有效动捕速度时
	 *        才传入正的 adaptation_dt。刚复位时 Fz_cmd_prev 和 adaptation_dt 均传 0；参考模型滑窗预热期间
	 *        adaptation_error_valid 传 false；residual 无效时仅将 Delta_Fz 传 0。
	 */
	float update(float u, float w, float q, float h, float nu_h, float Fb, float r_h,
		     float m, float G_bar, const DepthAdpParams &adp,
		     float Fz_min, float Fz_max, float Fz_cmd_prev, float Delta_Fz, float adaptation_dt,
		     float h_error_adaptation, float nu_h_error_adaptation, bool adaptation_error_valid);

	/**
	 * @brief 返回深度 MRAC 当前六维自适应参数估计值。
	 * @param 无。
	 * @return [_Lambda_hat, Theta_0, Theta_1, Theta_2, Theta_3, Theta_4]。
	 * @usage HydroPositionControl 生成 MRAC 调试遥测时读取。
	 */
	matrix::Vector<float, 6> get_adaptive_parameters() const { return _theta_hat; }

	/**
	 * @brief 返回深度 MRAC 最近一个有效物理样本周期实际用于积分的参数导数。
	 * @param 无。
	 * @return [Lambda_dot, Theta_0_dot, Theta_1_dot, Theta_2_dot, Theta_3_dot, Theta_4_dot]。
	 * @usage HydroPositionControl 生成低频 MRAC 调试遥测时读取；无新样本的控制周期保持最近值，
	 *        返回值已经过投影和变化率限幅，不代表每个100 Hz周期都发生了参数积分。
	 */
	matrix::Vector<float, 6> get_theta_dot() const { return _theta_dot; }

	/**
	 * @brief 返回深度 MRAC 五维 Theta 向量的欧氏范数。
	 * @param 无。
	 * @return [Theta_0, ..., Theta_4] 的范数，不包含 Lambda_hat。
	 * @usage 用于判断 HY_D_TMAX 投影边界是否限制自适应参数。
	 */
	float get_theta_norm() const;

	/**
	 * @brief 返回深度参考模型的当前位置状态。
	 * @param 无。
	 * @return 参考模型深度 h_m，单位 m，NED 向下为正。
	 * @usage HydroPositionControl 生成 MRAC 调试遥测时读取。
	 */
	float get_reference_value() const { return _xm(0); }

	/**
	 * @brief 返回深度参考模型的当前速度状态。
	 * @param 无。
	 * @return 参考模型深度速度 nu_h_m，向下为正，单位 m/s。
	 * @usage 专用深度 MRAC 调试话题用它对比旧的“当前时刻速度误差”和实际采用的同相位误差。
	 */
	float get_reference_velocity() const { return _xm(1); }

	/**
	 * @brief 返回最近一次 update() 接收到的同相位位置和速度误差。
	 * @param 无。
	 * @return [h-h_m, nu_h-nu_h_m]；输入无效时两个分量均为 NAN。
	 * @usage 专用深度 MRAC 调试话题记录自适应律实际使用的误差，而不是从其他异步话题重算。
	 */
	matrix::Vector<float, 2> get_adaptation_error() const { return _adaptation_error; }

	/**
	 * @brief 返回最近一次 update() 在参考模型推进前的当前时刻跟踪误差。
	 * @param 无。
	 * @return [h-h_m, nu_h-nu_h_m]，分别为 m 和 m/s。
	 * @usage 调试话题用它展示旧算法会混合使用的当前误差，并与同相位误差直接比较。
	 */
	matrix::Vector<float, 2> get_current_tracking_error() const { return _current_tracking_error; }

	/**
	 * @brief 返回最近一次 update() 计算的 Lyapunov 标量误差项 B^T P e。
	 * @param 无。
	 * @return B*(P12*e_h+P22*e_v)；同相位误差无效时为 NAN。
	 * @usage 用于直接判断自适应参数导数方向，避免只看 h 或 nu_h 作推断。
	 */
	float get_adaptation_error_term() const { return _adaptation_error_term; }

	/**
	 * @brief 判断最近一次 update() 是否真正启用了参数导数积分。
	 * @param 无。
	 * @return true 表示样本时基、误差、死区和残差门控均允许本次参数更新。
	 * @usage 每个 100 Hz 调试消息周期读取；与缓存的 theta_dot 配合区分新导数和历史导数。
	 */
	bool adaptation_updated() const { return _adaptation_updated; }

	/**
	 * @brief 判断最近一次 update() 是否因大分配残差冻结自适应。
	 * @param 无。
	 * @return true 表示大残差冻结条件成立。
	 * @usage 深度 MRAC 调试话题用于解释有有效样本但参数未更新的周期。
	 */
	bool adaptation_residual_frozen() const { return _adaptation_residual_frozen; }

	/**
	 * @brief 判断最近一次 update() 的同相位误差是否处于自适应死区内。
	 * @param 无。
	 * @return true 表示误差有效但范数没有超过 h_err_deadzone。
	 * @usage 深度 MRAC 调试话题用于解释参数冻结原因。
	 */
	bool adaptation_in_deadzone() const { return _adaptation_in_deadzone; }

private:
	bool _is_initialized{false};   // 标记是否初始化
	float _dt{0.f};                ///< 两次控制器运行的时间间隔，单位 s；只用于100 Hz参考模型推进。
	hrt_abstime _last_time_us{0};  // 上次控制器运行的 HRT 时间戳(us)，用整数避免长时运行精度下降
	// 持久化变量 (persistent)
	matrix::Vector<float, 6> _theta_hat;
	matrix::Vector<float, 6>
	_theta_dot; // 最近一个有效物理样本周期投影和限幅后的实际参数导数，供低频遥测读取。
	matrix::Vector<float, 2> _xm;  // 二维状态: [h_m; nu_h_m]
	matrix::Vector<float, 2> _adaptation_error; ///< 最近一次更新实际使用的同相位误差 [m, m/s]。
	matrix::Vector<float, 2> _current_tracking_error; ///< 参考模型推进前的当前测量误差 [m, m/s]。
	float _adaptation_error_term{NAN}; ///< 最近一次更新的 B^T P e；误差无效时为 NAN。
	bool _adaptation_updated{false}; ///< 最近一次 update() 是否真正执行了参数积分。
	bool _adaptation_residual_frozen{false}; ///< 最近一次 update() 是否触发大残差冻结。
	bool _adaptation_in_deadzone{false}; ///< 最近一次 update() 的有效误差是否落入死区。
};
