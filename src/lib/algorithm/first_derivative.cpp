/*
 * @Date: 2025-06-16 17:00:21
 * @LastEditTime: 2025-06-18 21:31:24
 * @LastEditors: wangwenshuai
 * @description:
 */
#include "first_derivative.hpp"

/**
 * @brief 使用滑动窗口线性回归计算一阶导
 *
 * 与直接两点差分或多段差分平均相比，线性回归会用窗口内全部位置-时间样本拟合一条直线，
 * 速度取该直线斜率。这样仍然是滑动窗口估计，但对位置噪声和采样周期抖动更不敏感。
 */
uint8_t FIRST_DERIVATIVE::OneDimesionCalc(uint8_t times, float position)
{
	return OneDimesionCalc(times, position, hrt_absolute_time());
}

uint8_t FIRST_DERIVATIVE::OneDimesionCalc(uint8_t times, float position, hrt_abstime timestamp)
{
	return OneDimesionCalc(times, position, timestamp, DEFAULT_OUTLIER_MIN_GATE);
}

uint8_t FIRST_DERIVATIVE::OneDimesionCalc(uint8_t times, float position, hrt_abstime timestamp, float outlier_min_gate)
{
	if ((times < 2) || (times > 100) || !isfinite(position)) {
		reset();
		return 0;
	}

	const hrt_abstime now = (timestamp != 0) ? timestamp : hrt_absolute_time();

	if (_window != times) {
		reset();
		_window = times;
	}

	if (_sample_count > 0) {
		const float dt = (now - _last_time) * 1e-6f;

		if ((now <= _last_time) || (dt > MAX_SAMPLE_INTERVAL)) {
			reset();
			_window = times;
		}
	}

	if (isOutlier(position, now, outlier_min_gate)) {
		_consecutive_rejects++;

		if (_consecutive_rejects >= MAX_CONSECUTIVE_REJECTS) {
			reset();
			_window = times;
		}

		return 0;
	}

	_pos[_index] = position;
	_time[_index] = now;
	_last_time = now;
	_index = (_index + 1) % _window;
	_consecutive_rejects = 0;

	if (_sample_count < _window) {
		_sample_count++;
	}

	if (_sample_count < _window) {
		return 0;
	}

	double slope = 0.0;
	double intercept = 0.0;
	double rms = 0.0;

	if (!fitLine(_sample_count, slope, intercept, rms)) {
		return 0;
	}

	_vel = static_cast<float>(slope);
	return 1;
}

void FIRST_DERIVATIVE::reset()
{
	_vel = 0.0f;
	_window = 0;
	_sample_count = 0;
	_index = 0;
	_consecutive_rejects = 0;
	_last_time = 0;
}

bool FIRST_DERIVATIVE::fitLine(uint8_t count, double &slope, double &intercept, double &rms) const
{
	if ((count < 2) || (_window == 0)) {
		return false;
	}

	const uint8_t start = (_sample_count < _window) ? 0 : _index;
	const hrt_abstime t0 = _time[start];

	double sum_t = 0.0;
	double sum_p = 0.0;
	double sum_tt = 0.0;
	double sum_tp = 0.0;

	for (uint8_t i = 0; i < count; i++) {
		const uint8_t sample_index = (start + i) % _window;
		const double t = static_cast<double>(_time[sample_index] - t0) * 1e-6;
		const double p = static_cast<double>(_pos[sample_index]);

		sum_t += t;
		sum_p += p;
		sum_tt += t * t;
		sum_tp += t * p;
	}

	const double n = static_cast<double>(count);
	const double denominator = n * sum_tt - sum_t * sum_t;

	if (denominator <= 1e-9) {
		return false;
	}

	slope = (n * sum_tp - sum_t * sum_p) / denominator;
	intercept = (sum_p - slope * sum_t) / n;

	double residual_square_sum = 0.0;

	for (uint8_t i = 0; i < count; i++) {
		const uint8_t sample_index = (start + i) % _window;
		const double t = static_cast<double>(_time[sample_index] - t0) * 1e-6;
		const double p = static_cast<double>(_pos[sample_index]);
		const double residual = p - (intercept + slope * t);

		residual_square_sum += residual * residual;
	}

	rms = sqrt(residual_square_sum / n);
	return true;
}

bool FIRST_DERIVATIVE::isOutlier(float position, hrt_abstime timestamp, float outlier_min_gate) const
{
	if (_sample_count < MIN_OUTLIER_SAMPLES) {
		return false;
	}

	double slope = 0.0;
	double intercept = 0.0;
	double rms = 0.0;

	if (!fitLine(_sample_count, slope, intercept, rms)) {
		return false;
	}

	const uint8_t start = (_sample_count < _window) ? 0 : _index;
	const double t = static_cast<double>(timestamp - _time[start]) * 1e-6;
	const double expected_position = intercept + slope * t;
	const double residual = fabs(static_cast<double>(position) - expected_position);
	const double min_gate = (isfinite(outlier_min_gate) && (outlier_min_gate > 0.0f)) ?
				static_cast<double>(outlier_min_gate) : static_cast<double>(DEFAULT_OUTLIER_MIN_GATE);
	const double gate = fmax(min_gate, static_cast<double>(OUTLIER_SIGMA_GATE) * rms);

	return residual > gate;
}
