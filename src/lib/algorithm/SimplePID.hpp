#pragma once

#include <drivers/drv_hrt.h>
#include <math.h>
#include <px4_platform_common/defines.h>

struct SimplePIDParams {
	float kp{0.f}; ///< 比例增益，用于生成 P 项。
	float ki{0.f}; ///< 积分增益，用于生成 I 项。
	float kd{0.f}; ///< 测量微分增益，用于生成无设定值冲击的 D 项。

	// 简单比例前馈：
	// ffout = kff * feedforward_input
	// 如果调用 update() 时不单独传 feedforward_input，则默认使用 setpoint。
	float kff{0.f}; ///< 前馈增益，与 feedforward_input 相乘。

	// 输出上下限；两者有限且 min_output <= max_output 时启用，相等可用于强制固定输出。
	float min_output{0.f}; ///< PID 物理输出下限。
	float max_output{0.f}; ///< PID 物理输出上限。

	// 积分输出限幅。注意这里限制的是 Iout，不是误差积分状态。
	// <= 0 表示不启用积分限幅。
	float integral_limit{0.f}; ///< I 项的对称绝对值上限；<= 0 时不单独限制 I 项。

	// 误差死区。<= 0 表示无死区。
	float deadband{0.f}; ///< 死区内停止 P 和 I 更新，保留前馈、已有 I 和测量阻尼。

	// dt 保护
	float dt_min{1e-4f}; ///< 允许积分和微分更新的最小周期，单位 s。
	float dt_max{0.1f};  ///< 允许积分和微分更新的最大周期，单位 s。
};

class SimplePID
{
public:
	/**
	 * @brief 构造零状态 SimplePID 控制器。
	 * @param 无。
	 * @return 无。
	 * @usage 作为模块持久成员构造，首个有效 update() 会建立时间和测量基准。
	 */
	SimplePID() = default;

	/**
	 * @brief 更新 PID。
	 *
	 * @param setpoint 目标值
	 * @param measurement 测量值
	 * @param params PID 参数
	 * @param feedforward_input 前馈输入；如果不传或传 NAN，则默认使用 setpoint
	 * @return 限幅后的 PID 输出；输入或运算结果非有限时安全返回 0。
	 * @usage 按控制周期调用；dt 由 PX4 HRT 内部测量。首帧 D 项为 0。
	 */
	float update(float setpoint, float measurement, const SimplePIDParams &params,
		     float feedforward_input = NAN);

	/**
	 * @brief 清除 PID 时间基准、积分和所有输出分量。
	 * @param 无。
	 * @return 无。
	 * @usage 离开 STAB、测量失效或切换控制器时调用。
	 */
	void reset();

	/**
	 * @brief 返回最近有效 PID 输出。
	 * @return 输出值。
	 * @usage 调试或状态发布时读取。
	 */
	float get_last_output() const { return _last_output; }

	/**
	 * @brief 返回最近前馈项。
	 * @return FF 项。
	 * @usage 调试 PID 分量时读取。
	 */
	float get_ffout() const { return _ffout; }

	/**
	 * @brief 返回最近比例项。
	 * @return P 项。
	 * @usage 调试 PID 分量时读取。
	 */
	float get_pout() const { return _pout; }

	/**
	 * @brief 返回当前积分项。
	 * @return I 项。
	 * @usage 调试积分和饱和状态时读取。
	 */
	float get_iout() const { return _iout; }

	/**
	 * @brief 返回最近微分项。
	 * @return D 项。
	 * @usage 调试 PID 分量时读取。
	 */
	float get_dout() const { return _dout; }

	/**
	 * @brief 返回最近原始误差。
	 * @return setpoint - measurement。
	 * @usage 调试跟踪误差时读取。
	 */
	float get_error() const { return _last_error; }

private:
	bool _initialized{false}; ///< 是否已建立 HRT 时间和上一次测量基准。
	float _dt{0.f}; ///< 两次控制器运行的时间间隔，单位 s。
	hrt_abstime _last_time_us{0}; ///< 上次运行的 HRT 时间戳，单位 us，避免 float 长时运行精度下降。

	float _last_error{0.f}; ///< 最近原始误差，供调试查询。
	float _last_measurement{0.f}; ///< 上一次有效测量，用于计算无设定值冲击的 D 项。
	float _last_output{0.f}; ///< 最近一次有效限幅输出。

	float _ffout{0.f}; ///< 最近前馈输出分量。
	float _pout{0.f};  ///< 最近比例输出分量。
	float _iout{0.f};  ///< 持久积分输出分量。
	float _dout{0.f};  ///< 最近微分输出分量。
};
