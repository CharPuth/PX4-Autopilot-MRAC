#pragma once

#include <stdint.h>
#include <drivers/drv_hrt.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	uint32_t s;
	uint16_t ms;
	uint16_t us;

} DWT_Time_t;

/**
 * PX4 版本的 DEV_TIMER_t。
 *
 * 原始裸机版本用 float 保存 begin_time / out_time。
 * 在 PX4 中建议直接用 hrt_abstime，也就是 uint64_t 微秒时间戳。
 */
typedef struct {
	hrt_abstime begin_time_us;   // 开始计时的 PX4 HRT 时间，单位 us
	hrt_abstime out_time_us;     // 超时时间，单位 us
	uint8_t is_time_out;         // 是否已经超时
	uint8_t is_start_once;       // 是否至少启动过一次

} DEV_TIMER_t;

/**
 * @brief 获取两次调用之间的时间间隔，单位 s。
 *
 * @param last_time_us 输入输出参数，保存上一次调用的 PX4 HRT 微秒时间戳。
 * @return 有效的相邻调用间隔；首次调用、空指针或时钟回退时返回 0。
 * @usage 调用者将持久化的 hrt_abstime 变量地址传入，并在本地按控制周期判断 dt 上限。
 *
 * 时间差始终在 uint64 微秒域中计算，只把已经很小的时间差转为 float 秒，
 * 避免长时间运行后对两个大的 float 绝对时间做差而丢失精度。
 */
float DWT_GetDeltaT(hrt_abstime *last_time_us);

/**
 * @brief 获取当前 PX4 HRT 时间，单位 s。
 * @return 从 HRT 时间基准起算的双精度秒数。
 * @usage 用于时间线记录；计算控制周期应优先使用 DWT_GetDeltaT()。
 */
double DWT_GetTimeline_s(void);

/**
 * @brief 获取当前 PX4 HRT 时间，单位 ms。
 * @return 从 HRT 时间基准起算的双精度毫秒数。
 * @usage 用于毫秒时间线记录，不用于精密控制周期做差。
 */
double DWT_GetTimeline_ms(void);

/**
 * @brief 获取当前 PX4 HRT 时间，单位 us。
 */
uint64_t DWT_GetTimeline_us(void);

/**
 * @brief 立即重新开始计时。
 */
void DEV_TIMER_StartTimer(DEV_TIMER_t *timer, float timeOut);

/**
 * @brief 只在第一次调用或已经超时后重新开始计时。
 */
void DEV_TIMER_StartTimerOne(DEV_TIMER_t *timer, float timeOut);

/**
 * @brief 判断是否超时。
 *
 * @return true：已超时；false：未超时
 */
bool DEV_TIMER_TimeOut(DEV_TIMER_t *timer);

#ifdef __cplusplus
}
#endif
