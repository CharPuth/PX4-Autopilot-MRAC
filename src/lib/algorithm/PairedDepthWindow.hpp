#pragma once

#include <drivers/drv_hrt.h>

#include <stdint.h>

/**
 * @brief 使用同一组已接受动捕样本的时间轴拟合实际深度和参考模型深度的位置与速度。
 *
 * @usage 只把实际深度估计器已接受的深度样本传入；每次同时保存接收该样本的控制周期参考值，
 *        用相同窗口消除滑窗中心延迟差。这里不声称补偿动捕发送到PX4之间的可变传输延迟。
 */
class PairedDepthWindow
{
public:
	/**
	 * @brief 成对窗口在共同平均时间点上的拟合状态。
	 */
	struct State {
		hrt_abstime timestamp_sample{0}; ///< 当前窗口的平均动捕时间坐标，单位 us。
		float depth{0.f}; ///< 窗口平均时刻的实际深度，NED 向下为正，单位 m。
		float depth_reference{0.f}; ///< 窗口平均时刻的参考模型深度，NED 向下为正，单位 m。
		float velocity{0.f}; ///< 实际深度最小二乘斜率，向下为正，单位 m/s。
		float velocity_reference{0.f}; ///< 参考模型深度最小二乘斜率，向下为正，单位 m/s。
	};

	/**
	 * @brief 清空全部样本和最近拟合状态。
	 *
	 * @param 无。
	 * @return 无。
	 * @usage MRAC复位、控制状态失效或窗口长度变化时调用。
	 */
	void reset();

	/**
	 * @brief 写入一对同时间戳深度样本并在窗口填满后完成最小二乘拟合。
	 *
	 * @param depth 实际深度样本，NED向下为正，单位m。
	 * @param depth_reference 接收当前动捕样本的控制周期参考模型深度，NED向下为正，单位m。
	 * @param timestamp_sample 实际深度样本的物理时间戳，也是两条拟合轨迹共用的回归时间坐标，单位us。
	 * @param window_size 滑动窗口样本数，内部限制在2..100。
	 * @return true表示本样本生成了新的有效成对状态；false表示输入无效或窗口仍在预热。
	 * @usage 每个被实际深度轴接受的新动捕样本调用一次；成功后通过state()读取结果。
	 */
	bool update(float depth, float depth_reference, hrt_abstime timestamp_sample, uint8_t window_size);

	/**
	 * @brief 返回最近一次有效的成对窗口拟合状态。
	 *
	 * @param 无。
	 * @return 最近一次State的常量引用。
	 * @usage 仅在update()返回true后用于当前物理样本的深度MRAC参数更新。
	 */
	const State &state() const { return _state; }

	/**
	 * @brief 判断当前缓存是否来自一个完整且成功拟合的共同窗口。
	 *
	 * @param 无。
	 * @return true表示state()有效；窗口重置、重新预热或拟合失败时返回false。
	 * @usage 每次update()后读取，避免窗口长度变化或时间异常后继续使用重置前的旧状态。
	 */
	bool state_valid() const { return _state_valid; }

private:
	static constexpr uint8_t MAX_WINDOW_SIZE{100}; ///< 与VelocityCalc允许的最大窗口长度一致。
	static constexpr float MAX_SAMPLE_INTERVAL{0.5f}; ///< 相邻深度样本最大允许间隔，单位s。

	float _depth[MAX_WINDOW_SIZE] {}; ///< 实际深度环形缓冲，单位m。
	float _depth_reference[MAX_WINDOW_SIZE] {}; ///< 参考模型深度环形缓冲，单位m。
	hrt_abstime _timestamp[MAX_WINDOW_SIZE] {}; ///< 两条深度轨迹共用的物理采样时间戳，单位us。
	uint8_t _window_size{0}; ///< 当前生效窗口长度。
	uint8_t _sample_count{0}; ///< 当前已积累的有效成对样本数。
	uint8_t _next_index{0}; ///< 下一对样本的环形缓冲写入位置。
	hrt_abstime _last_timestamp{0}; ///< 上一对样本时间戳，单位us。
	State _state{}; ///< 最近一次有效拟合输出。
	bool _state_valid{false}; ///< state()是否由当前完整窗口成功拟合得到。
};
