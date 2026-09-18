#include "SimplePID.hpp"
#include "lib/algorithm/timer.h"
#include <mathlib/mathlib.h>

namespace
{
/**
 * @brief 将有限输入原样返回，将 NaN/Inf 增益安全替换为 0。
 * @param x 待检查标量。
 * @return 有限的 x 或 0。
 * @usage SimplePID::update() 在计算各项前用于清洗增益。
 */
float finite_or_zero(float x) { return PX4_ISFINITE(x) ? x : 0.f; }

/**
 * @brief 将有限正数原样返回，其余值替换为 0。
 * @param x 待检查标量。
 * @return 正的有限值或 0。
 * @usage 用于解析积分限幅和死区幅值。
 */
float positive_or_zero(float x)
{
	return (PX4_ISFINITE(x) && x > 0.f) ? x : 0.f;
}

/**
 * @brief 按对称绝对值上限限制标量。
 * @param x 待限幅值。
 * @param abs_max 绝对值上限；非正或非有限时禁用限幅。
 * @return 限幅后的值。
 * @usage 限制 PID 的 I 项。
 */
float abs_limit(float x, float abs_max)
{
	if (PX4_ISFINITE(abs_max) && abs_max > 0.f) {
		return math::constrain(x, -abs_max, abs_max);
	}

	return x;
}

/**
 * @brief 判断 PID 输出上下限是否可用。
 * @param params PID 参数，读取 min_output 和 max_output。
 * @return 上下限都有限且下限不大于上限时返回 true；相等表示固定输出。
 * @usage 输出限幅和积分 anti-windup 共用该判断。
 */
bool output_limits_valid(const SimplePIDParams &params)
{
	return PX4_ISFINITE(params.min_output) && PX4_ISFINITE(params.max_output) &&
	       (params.min_output <= params.max_output);
}

/**
 * @brief 按 PID 的非对称物理输出范围限幅。
 * @param x 待限幅的 PID 各分量之和。
 * @param params PID 参数，提供输出上下限。
 * @return 限幅后的输出；上下限无效时原样返回 x。
 * @usage SimplePID::update() 在输出及 anti-windup 判断中调用。
 */
float constrain_output(float x, const SimplePIDParams &params)
{
	return output_limits_valid(params)
	       ? math::constrain(x, params.min_output, params.max_output)
	       : x;
}

} // namespace

float SimplePID::update(float setpoint, float measurement,
			const SimplePIDParams &params,
			float feedforward_input, bool integral_enabled,
			bool measurement_updated, hrt_abstime measurement_timestamp)
{
	// 非有限状态不能继续使用旧积分和微分基准，否则恢复时会产生尖峰。
	if (!PX4_ISFINITE(setpoint) || !PX4_ISFINITE(measurement)) {
		reset();
		return 0.f;
	}

	if (!_initialized) {
		// 首帧必须同时建立控制时钟和测量基准。只重置时钟会在下一帧把绝对测量值误当作变化量。
		_dt = 0.f;
		_last_time_us = hrt_absolute_time();
		_last_measurement_timestamp = (measurement_timestamp != 0) ? measurement_timestamp : _last_time_us;
		_last_measurement_update_time_us = _last_time_us;
		_last_error = setpoint - measurement;
		_last_measurement = measurement;
		_initialized = true;
	}

	const float error = setpoint - measurement;
	const float kp = finite_or_zero(params.kp);
	const float ki = finite_or_zero(params.ki);
	const float kd = finite_or_zero(params.kd);
	const float kff = finite_or_zero(params.kff);
	const float integral_limit = positive_or_zero(params.integral_limit);
	const float deadband = positive_or_zero(params.deadband);
	const float controlled_error =
		(deadband > 0.f && fabsf(error) <= deadband) ? 0.f : error;
	const float ff_input =
		PX4_ISFINITE(feedforward_input) ? feedforward_input : setpoint;

	_ffout = kff * ff_input;
	_pout = kp * controlled_error;

	_dt = DWT_GetDeltaT(&_last_time_us);
	const float dt_min = (PX4_ISFINITE(params.dt_min) && (params.dt_min > 0.f)) ? params.dt_min : 1e-4f;
	const float dt_max = (PX4_ISFINITE(params.dt_max) && (params.dt_max >= dt_min)) ? params.dt_max : 0.1f;
	const bool dt_valid = PX4_ISFINITE(_dt) && (_dt >= dt_min) && (_dt <= dt_max);

	if (measurement_updated) {
		const hrt_abstime current_measurement_timestamp =
			(measurement_timestamp != 0) ? measurement_timestamp : hrt_absolute_time();
		float measurement_dt{0.f};

		if ((_last_measurement_timestamp != 0)
		    && (current_measurement_timestamp > _last_measurement_timestamp)) {
			const hrt_abstime measurement_interval_us =
				current_measurement_timestamp - _last_measurement_timestamp;
			measurement_dt = static_cast<float>(measurement_interval_us) * 1e-6f;
		}

		const bool measurement_dt_valid = PX4_ISFINITE(measurement_dt)
						  && (measurement_dt >= dt_min) && (measurement_dt <= dt_max);

		if (measurement_dt_valid) {
			// 测量微分使用物理采样间隔，避免低频测量在100 Hz控制循环中被放大成脉冲。
			const float measurement_rate = (measurement - _last_measurement) / measurement_dt;
			_dout = PX4_ISFINITE(measurement_rate) ? -kd * measurement_rate : 0.f;

		} else {
			// 时间戳首次建立、倒退或间隔过大时只重建基准，不生成微分冲击。
			_dout = 0.f;
		}

		_last_measurement = measurement;
		_last_measurement_timestamp = current_measurement_timestamp;
		_last_measurement_update_time_us = _last_time_us;

	} else if ((_last_measurement_update_time_us != 0) && (_last_time_us >= _last_measurement_update_time_us)) {
		const float measurement_age = static_cast<float>(_last_time_us - _last_measurement_update_time_us) * 1e-6f;

		if (measurement_age > dt_max) {
			// 动捕短暂保持期间零阶保持D项；超过允许测量间隔后清零，避免断流时持续施加旧阻尼力。
			_dout = 0.f;
		}
	}

	if (dt_valid && integral_enabled) {
		const float integral_delta = ki * controlled_error * _dt;
		const float candidate_i = abs_limit(_iout + integral_delta, integral_limit);
		const float candidate_sum = _ffout + _pout + candidate_i + _dout;

		// 只禁止将 I 项继续推向已经饱和的方向；反向积分仍然允许，以便退出饱和。
		const bool drives_upper_saturation = output_limits_valid(params) &&
						     candidate_sum > params.max_output &&
						     integral_delta > 0.f;
		const bool drives_lower_saturation = output_limits_valid(params) &&
						     candidate_sum < params.min_output &&
						     integral_delta < 0.f;

		if (!drives_upper_saturation && !drives_lower_saturation && PX4_ISFINITE(candidate_i)) {
			_iout = candidate_i;
		}
	}

	const float output = constrain_output(_ffout + _pout + _iout + _dout, params);

	if (!PX4_ISFINITE(output)) {
		// 计算异常时禁止继续输出上一帧非零指令。
		reset();
		return 0.f;
	}

	_last_error = error;
	_last_output = output;

	return _last_output;
}

void SimplePID::reset()
{
	_dt = 0.f;
	_last_time_us = 0;
	_last_measurement_timestamp = 0;
	_last_measurement_update_time_us = 0;

	_ffout = 0.f;
	_pout = 0.f;
	_iout = 0.f;
	_dout = 0.f;
	_last_output = 0.f;
	_last_error = 0.f;
	_last_measurement = 0.f;

	// 下一次有效 update() 必须用届时的实际测量重新建立微分基准。
	_initialized = false;
}
