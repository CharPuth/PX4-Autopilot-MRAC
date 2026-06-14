/*
 * @Date: 2025-06-16 17:00:28
 * @LastEditTime: 2025-06-18 11:10:20
 * @LastEditors: wangwenshuai
 * @description:
 */
#pragma once

#include <drivers/drv_hrt.h>
#include <math.h>
#include <stdio.h>

#define D2R(angle) ((angle) * M_PI / (double)180.0f)

#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif

class FIRST_DERIVATIVE
{
public:
	FIRST_DERIVATIVE() = default;
	~FIRST_DERIVATIVE() = default;
	uint8_t OneDimesionCalc(uint8_t times, float position);
	uint8_t OneDimesionCalc(uint8_t times, float position, hrt_abstime timestamp);
	uint8_t OneDimesionCalc(uint8_t times, float position, hrt_abstime timestamp, float outlier_min_gate);

	float _vel{};  // 计算得到的速度

private:
	void reset();
	bool fitLine(uint8_t count, double &slope, double &intercept, double &rms) const;
	bool isOutlier(float position, hrt_abstime timestamp, float outlier_min_gate) const;

	float _pos[100] {};
	hrt_abstime _time[100] {};
	uint8_t _window{0};
	uint8_t _sample_count{0};
	uint8_t _index{0};
	uint8_t _consecutive_rejects{0};
	hrt_abstime _last_time{0};

	static constexpr float MAX_SAMPLE_INTERVAL{0.5f};
	static constexpr float DEFAULT_OUTLIER_MIN_GATE{0.15f};
	static constexpr float OUTLIER_SIGMA_GATE{6.0f};
	static constexpr uint8_t MIN_OUTLIER_SAMPLES{4};
	static constexpr uint8_t MAX_CONSECUTIVE_REJECTS{3};
};
