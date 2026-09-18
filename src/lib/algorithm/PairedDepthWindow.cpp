#include "PairedDepthWindow.hpp"

#include <mathlib/mathlib.h>

#include <cmath>

/**
 * @brief 清空成对深度滑窗的样本、索引和输出状态。
 *
 * @param 无。
 * @return 无。
 * @usage MRAC复位、输入时间异常或窗口长度变化时调用。
 */
void PairedDepthWindow::reset()
{
	_window_size = 0;
	_sample_count = 0;
	_next_index = 0;
	_last_timestamp = 0;
	_state = State{};
	_state_valid = false;
}

/**
 * @brief 写入实际深度和接收周期参考深度，并在共同回归时间坐标上计算两条最小二乘直线。
 *
 * @param depth 实际深度样本，单位m。
 * @param depth_reference 接收当前动捕样本的控制周期参考模型深度，单位m。
 * @param timestamp_sample 实际样本物理时间戳及两条轨迹共用的回归时间坐标，单位us。
 * @param window_size 请求的窗口样本数，内部限制在2..100。
 * @return true表示本次产生新拟合；false表示输入无效或窗口未填满。
 * @usage 由HydroPositionControl在实际深度轴接受新样本后调用。
 */
bool PairedDepthWindow::update(float depth, float depth_reference, hrt_abstime timestamp_sample,
			       uint8_t window_size)
{
	if (!PX4_ISFINITE(depth) || !PX4_ISFINITE(depth_reference) || (timestamp_sample == 0)) {
		reset();
		return false;
	}

	const uint8_t constrained_window = math::constrain(window_size, static_cast<uint8_t>(2), MAX_WINDOW_SIZE);

	if (_window_size != constrained_window) {
		reset();
		_window_size = constrained_window;
	}

	if (_last_timestamp != 0) {
		if (timestamp_sample <= _last_timestamp) {
			reset();
			_window_size = constrained_window;

		} else {
			const float sample_interval = static_cast<float>(timestamp_sample - _last_timestamp) * 1e-6f;

			if (sample_interval > MAX_SAMPLE_INTERVAL) {
				reset();
				_window_size = constrained_window;
			}
		}
	}

	_depth[_next_index] = depth;
	_depth_reference[_next_index] = depth_reference;
	_timestamp[_next_index] = timestamp_sample;
	_last_timestamp = timestamp_sample;
	_next_index = (_next_index + 1) % _window_size;

	if (_sample_count < _window_size) {
		_sample_count++;
	}

	if (_sample_count < _window_size) {
		return false;
	}

	// 窗口内容已经变化；只有本次完整拟合成功后，新的state才允许被消费。
	_state_valid = false;

	const uint8_t start = _next_index; // 窗口已满时_next_index始终指向最老样本。
	const hrt_abstime time_origin = _timestamp[start];
	double sum_time = 0.0;
	double sum_time_squared = 0.0;
	double sum_depth = 0.0;
	double sum_depth_reference = 0.0;
	double sum_time_depth = 0.0;
	double sum_time_depth_reference = 0.0;

	for (uint8_t sample = 0; sample < _sample_count; ++sample) {
		const uint8_t index = (start + sample) % _window_size;
		const double time = static_cast<double>(_timestamp[index] - time_origin) * 1e-6;
		const double actual = static_cast<double>(_depth[index]);
		const double reference = static_cast<double>(_depth_reference[index]);
		sum_time += time;
		sum_time_squared += time * time;
		sum_depth += actual;
		sum_depth_reference += reference;
		sum_time_depth += time * actual;
		sum_time_depth_reference += time * reference;
	}

	const double sample_count = static_cast<double>(_sample_count);
	const double denominator = sample_count * sum_time_squared - sum_time * sum_time;

	if (denominator <= 1e-9) {
		return false;
	}

	const double mean_time = sum_time / sample_count;
	_state.timestamp_sample = time_origin + static_cast<hrt_abstime>(llround(mean_time * 1e6));
	// 最小二乘直线在平均时间点必定穿过样本均值，因此这里直接保存两条轨迹的均值。
	_state.depth = static_cast<float>(sum_depth / sample_count);
	_state.depth_reference = static_cast<float>(sum_depth_reference / sample_count);
	_state.velocity = static_cast<float>((sample_count * sum_time_depth - sum_time * sum_depth) / denominator);
	_state.velocity_reference = static_cast<float>((sample_count * sum_time_depth_reference
				    - sum_time * sum_depth_reference) / denominator);
	_state_valid = PX4_ISFINITE(_state.depth) && PX4_ISFINITE(_state.depth_reference)
		       && PX4_ISFINITE(_state.velocity) && PX4_ISFINITE(_state.velocity_reference);
	return _state_valid;
}
