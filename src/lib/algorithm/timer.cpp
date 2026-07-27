#include "timer.h"

#include <math.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/posix.h>

namespace
{

static constexpr double US_PER_S = 1000000.0;
static constexpr double MS_PER_S = 1000.0;

/**
 * @brief 把秒转换为微秒。
 *
 * 非法值、负值、0 都按 0 us 处理。
 */
static hrt_abstime seconds_to_us(float seconds)
{
	if (!PX4_ISFINITE(seconds) || seconds <= 0.f) {
		return 0;
	}

	return static_cast<hrt_abstime>(static_cast<double>(seconds) * US_PER_S + 0.5);
}

/**
 * @brief 计算从 start 到当前的时间差，单位 us。
 */
static hrt_abstime elapsed_since_us(hrt_abstime start)
{
	const hrt_abstime now = hrt_absolute_time();

	if (now >= start) {
		return now - start;
	}

	return 0;
}

} // namespace

double DWT_GetTimeline_s(void)
{
	return static_cast<double>(hrt_absolute_time()) / US_PER_S;
}

float DWT_GetDeltaT(hrt_abstime *last_time_us)
{
	if (last_time_us == nullptr) {
		return 0.f;
	}

	const hrt_abstime now_us = hrt_absolute_time();

	// 首次调用或 HRT 时钟回退时只重置时间基准，不输出错误的大 dt。
	if ((*last_time_us == 0) || (now_us <= *last_time_us)) {
		*last_time_us = now_us;
		return 0.f;
	}

	const hrt_abstime elapsed_us = now_us - *last_time_us;
	*last_time_us = now_us;

	// 只转换相邻调用的小时间差，float 精度不再受系统已运行时长影响。
	return static_cast<float>(static_cast<double>(elapsed_us) / US_PER_S);
}

double DWT_GetTimeline_ms(void)
{
	return static_cast<double>(hrt_absolute_time()) / MS_PER_S;
}

uint64_t DWT_GetTimeline_us(void)
{
	return static_cast<uint64_t>(hrt_absolute_time());
}

void DEV_TIMER_StartTimer(DEV_TIMER_t *timer, float timeOut)
{
	if (timer == nullptr) {
		return;
	}

	timer->out_time_us = seconds_to_us(timeOut);
	timer->begin_time_us = hrt_absolute_time();
	// 重新启动时顺手把 is_time_out 清掉，避免反复调用时每次都重置 begin_time。
	timer->is_time_out = 0;
	timer->is_start_once = 1;
}

void DEV_TIMER_StartTimerOne(DEV_TIMER_t *timer, float timeOut)
{
	if (timer == nullptr) {
		return;
	}

	// 第一次调用，直接启动。
	if (!timer->is_start_once) {
		DEV_TIMER_StartTimer(timer, timeOut);
		return;
	}

	// 已经超时后，允许重新启动。
	if (timer->is_time_out) {
		DEV_TIMER_StartTimer(timer, timeOut);
	}
}

bool DEV_TIMER_TimeOut(DEV_TIMER_t *timer)
{
	if (timer == nullptr) {
		return 0;
	}

	// 没启动过的 timer 不认为超时。
	if (!timer->is_start_once) {
		timer->is_time_out = 0;
		return false;
	}

	const hrt_abstime elapsed_us = elapsed_since_us(timer->begin_time_us);

	if (elapsed_us >= timer->out_time_us) {
		timer->is_time_out = 1;
		return true;
	}

	timer->is_time_out = 0;
	return false;
}
