#include <gtest/gtest.h>

#include "SimplePID.hpp"

namespace
{
hrt_abstime g_pid_test_time_us{1'000'000}; ///< 单元测试控制的HRT时间，单位us。

/**
 * @brief 构造只保留测量微分项的PID测试参数。
 *
 * @param 无。
 * @return Kd=1、输出限幅足够宽且允许100 ms以内时间步的PID参数。
 * @usage 多速率测量和复位测试用该参数隔离D项行为。
 */
SimplePIDParams derivativeOnlyParams()
{
	SimplePIDParams params{};
	params.kd = 1.f;
	params.min_output = -100.f;
	params.max_output = 100.f;
	params.dt_min = 1e-4f;
	params.dt_max = 0.1f;
	return params;
}
} // namespace

extern "C" {
	/**
	 * @brief 返回单元测试显式控制的HRT时间。
	 *
	 * @param 无。
	 * @return 当前测试时间，单位us。
	 * @usage timer.cpp和SimplePID通过该桩函数获得确定性控制周期。
	 */
	hrt_abstime hrt_absolute_time()
	{
		return g_pid_test_time_us;
	}
}

/**
 * @brief 功能：验证复位后的首个非零测量只建立D项基准，不产生虚假冲击。
 *
 * @param 无；测试数据在函数内构造。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 由unit-simplePID测试程序自动执行。
 */
TEST(SimplePIDTiming, ResetUsesFirstMeasurementAsDerivativeBaseline)
{
	g_pid_test_time_us = 1'000'000;
	SimplePID controller{};
	const SimplePIDParams params = derivativeOnlyParams();
	controller.reset();

	EXPECT_FLOAT_EQ(controller.update(0.f, 5.f, params, 0.f, true, true, 1'000'000), 0.f);
	EXPECT_FLOAT_EQ(controller.get_dout(), 0.f);

	g_pid_test_time_us += 10'000;
	EXPECT_FLOAT_EQ(controller.update(0.f, 5.f, params, 0.f, true, false, 1'000'000), 0.f);
	EXPECT_FLOAT_EQ(controller.get_dout(), 0.f);
}

/**
 * @brief 功能：验证100 Hz控制循环中的D项使用真实物理测量间隔。
 *
 * @param 无；控制周期为10 ms，物理测量周期为50 ms。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 防止50 ms位置变化被错误除以10 ms而放大五倍。
 */
TEST(SimplePIDTiming, DerivativeUsesPhysicalMeasurementInterval)
{
	g_pid_test_time_us = 2'000'000;
	SimplePID controller{};
	const SimplePIDParams params = derivativeOnlyParams();
	(void)controller.update(0.f, 0.f, params, 0.f, true, true, 2'000'000);

	for (int cycle = 1; cycle < 5; ++cycle) {
		g_pid_test_time_us += 10'000;
		EXPECT_FLOAT_EQ(controller.update(0.f, 0.f, params, 0.f, true, false, 2'000'000), 0.f);
	}

	g_pid_test_time_us += 10'000;
	const float output = controller.update(0.f, 0.1f, params, 0.f, true, true, 2'050'000);
	EXPECT_NEAR(output, -2.f, 1e-5f);
	EXPECT_NEAR(controller.get_dout(), -2.f, 1e-5f);

	// 样本间隔内按零阶保持最近的有效测量导数，避免一帧尖峰后立即归零。
	g_pid_test_time_us += 10'000;
	EXPECT_NEAR(controller.update(0.f, 0.1f, params, 0.f, true, false, 2'050'000), -2.f, 1e-5f);

	// 连续缺少新测量超过100 ms后必须撤销旧D项，不能一直保持到0.5 s watchdog超时。
	for (int cycle = 0; cycle < 10; ++cycle) {
		g_pid_test_time_us += 10'000;
		(void)controller.update(0.f, 0.1f, params, 0.f, true, false, 2'050'000);
	}

	EXPECT_FLOAT_EQ(controller.get_dout(), 0.f);
}

/**
 * @brief 功能：验证过大的测量间隔只重建D项时间基准。
 *
 * @param 无；第二个物理样本比第一个晚100.001 ms。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 断流恢复时禁止用长时间累计的位置差生成微分冲击。
 */
TEST(SimplePIDTiming, RejectsExcessiveMeasurementInterval)
{
	g_pid_test_time_us = 3'000'000;
	SimplePID controller{};
	const SimplePIDParams params = derivativeOnlyParams();
	(void)controller.update(0.f, 1.f, params, 0.f, true, true, 3'000'000);

	g_pid_test_time_us += 10'000;
	EXPECT_FLOAT_EQ(controller.update(0.f, 2.f, params, 0.f, true, true, 3'100'001), 0.f);
	EXPECT_FLOAT_EQ(controller.get_dout(), 0.f);
}
