#pragma once

#include <px4_platform_common/defines.h>

namespace hydro_control
{

static constexpr float MOTOR_OUTPUT_START_THRESHOLD{-0.7f}; ///< 油门严格大于该值时才允许水下推进器输出。

/**
 * @brief 判断当前遥控油门是否允许水下推进器输出。
 *
 * @param manual_input_valid manual_control_setpoint 的有效标志。
 * @param throttle 当前油门杆输入，协议范围通常为 [-1, 1]。
 * @return 输入有效、油门有限且严格大于 MOTOR_OUTPUT_START_THRESHOLD 时返回 true。
 * @usage Hydro 控制器和分配器共同调用，保证积分、自适应和电机约束使用完全相同的启停边界。
 */
inline bool is_motor_output_enabled(bool manual_input_valid, float throttle)
{
	return manual_input_valid && PX4_ISFINITE(throttle) && (throttle > MOTOR_OUTPUT_START_THRESHOLD);
}

} // namespace hydro_control
