#include <gtest/gtest.h>

#include "PairedDepthWindow.hpp"

/**
 * @brief 功能：验证不等间隔采样时两条深度轨迹在同一个窗口平均时刻完成拟合。
 *
 * @param 无；测试内构造两条斜率不同的精确直线。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 由unit-pairedDepthWindow自动执行，防止位置和速度误差再次落在不同时刻。
 */
TEST(PairedDepthWindow, FitsBothTrajectoriesAtOneMeanTimestamp)
{
	PairedDepthWindow window{};
	constexpr hrt_abstime origin = 1'000'000;
	constexpr hrt_abstime timestamps[] {origin, origin + 20'000, origin + 50'000, origin + 90'000};

	for (uint8_t index = 0; index < 4; ++index) {
		const float time = static_cast<float>(timestamps[index] - origin) * 1e-6f;
		const float depth = 2.f + 0.3f * time;
		const float reference = -1.f - 0.1f * time;
		const bool updated = window.update(depth, reference, timestamps[index], 4);
		EXPECT_EQ(updated, index == 3);
		EXPECT_EQ(window.state_valid(), index == 3);
	}

	const PairedDepthWindow::State &state = window.state();
	EXPECT_EQ(state.timestamp_sample, origin + 40'000);
	EXPECT_NEAR(state.depth, 2.f + 0.3f * 0.04f, 1e-6f);
	EXPECT_NEAR(state.depth_reference, -1.f - 0.1f * 0.04f, 1e-6f);
	EXPECT_NEAR(state.velocity, 0.3f, 1e-5f);
	EXPECT_NEAR(state.velocity_reference, -0.1f, 1e-5f);
}

/**
 * @brief 功能：验证时间倒退会清空成对窗口，禁止新旧时间序列混合。
 *
 * @param 无；先填满窗口，再写入更早时间戳并重新预热。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 由unit-pairedDepthWindow自动执行，覆盖动捕时间源重启路径。
 */
TEST(PairedDepthWindow, TimestampRegressionRestartsBothTrajectories)
{
	PairedDepthWindow window{};
	EXPECT_FALSE(window.update(0.f, 0.f, 2'000'000, 2));
	EXPECT_TRUE(window.update(0.01f, 0.02f, 2'010'000, 2));

	EXPECT_FALSE(window.update(1.f, 2.f, 1'000'000, 2));
	EXPECT_FALSE(window.state_valid());
	EXPECT_TRUE(window.update(1.01f, 2.02f, 1'010'000, 2));
	EXPECT_TRUE(window.state_valid());

	const PairedDepthWindow::State &state = window.state();
	EXPECT_EQ(state.timestamp_sample, 1'005'000);
	EXPECT_NEAR(state.depth, 1.005f, 1e-6f);
	EXPECT_NEAR(state.depth_reference, 2.01f, 1e-6f);
	EXPECT_NEAR(state.velocity, 1.f, 1e-5f);
	EXPECT_NEAR(state.velocity_reference, 2.f, 1e-5f);
}

/**
 * @brief 功能：验证窗口长度变化会同时重置实际和参考轨迹。
 *
 * @param 无；先生成二点窗口结果，再切换到三点窗口。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 由unit-pairedDepthWindow自动执行，覆盖运行时修改HY_VEL_WIN的路径。
 */
TEST(PairedDepthWindow, WindowSizeChangeRequiresCommonWarmup)
{
	PairedDepthWindow window{};
	EXPECT_FALSE(window.update(0.f, 0.f, 3'000'000, 2));
	EXPECT_TRUE(window.update(0.01f, 0.01f, 3'010'000, 2));

	EXPECT_FALSE(window.update(0.02f, 0.02f, 3'020'000, 3));
	EXPECT_FALSE(window.state_valid());
	EXPECT_FALSE(window.update(0.03f, 0.03f, 3'030'000, 3));
	EXPECT_TRUE(window.update(0.04f, 0.04f, 3'040'000, 3));
}
