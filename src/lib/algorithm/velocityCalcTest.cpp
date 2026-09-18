#include <gtest/gtest.h>

#include "velocityCalc.hpp"

extern "C" {
	/**
	 * @brief 为独立 VelocityCalc 单元测试提供时钟桩函数。
	 *
	 * @return 固定为 0；测试均显式传入样本时间戳。
	 * @usage 链接 velocityCalc.cpp 时替代平台 HRT 实现。
	 */
	hrt_abstime hrt_absolute_time()
	{
		return 0;
	}
}

/**
 * @brief 构造滑动窗口单元测试使用的参数。
 *
 * @return 四点窗口和宽松跳点门限。
 * @usage 各测试用例共享同一组确定性参数。
 */
static VelocityCalc::Params testParams()
{
	VelocityCalc::Params params{};
	params.sliding_window = 4;
	params.outlier_min_gate = 10.f;
	return params;
}

/**
 * @brief 功能：验证不等间隔的位置样本仍能恢复三轴匀速运动。
 *
 * @param 无；测试数据在函数内构造。
 * @return 无；通过 GoogleTest 断言报告结果。
 * @usage 由 unit-velocityCalc 测试程序自动执行。
 */
TEST(VelocityCalcSlidingWindow, RecoversLinearVelocityWithIrregularTimestamps)
{
	VelocityCalc estimator{};
	const VelocityCalc::Params params = testParams();
	const matrix::Vector3f expected_velocity(1.5f, -0.4f, 0.2f);
	const hrt_abstime timestamps[] {1'000'000, 1'047'000, 1'101'000, 1'154'000};

	for (size_t i = 0; i < sizeof(timestamps) / sizeof(timestamps[0]); i++) {
		const float time_s = static_cast<float>(timestamps[i] - timestamps[0]) * 1e-6f;
		const matrix::Vector3f position = matrix::Vector3f(2.f, -1.f, 0.5f) + expected_velocity * time_s;
		const bool ready = estimator.update(position, timestamps[i], params);
		EXPECT_EQ(ready, i == 3);
		EXPECT_EQ(estimator.velocity_updated(), i == 3);
		EXPECT_TRUE(estimator.sample_accepted());
	}

	for (uint8_t axis = 0; axis < 3; axis++) {
		EXPECT_NEAR(estimator.velocity()(axis), expected_velocity(axis), 1e-5f);
	}
}

/**
 * @brief 功能：验证实验使用的五点窗口在50 Hz和60 Hz动捕下都能恢复同一匀速运动。
 *
 * @param 无；分别构造20 ms固定周期和16.666/16.667 ms交替周期的位置样本。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 覆盖HY_VEL_WIN=5以及计划使用的两档动捕更新频率。
 */
TEST(VelocityCalcSlidingWindow, FiveSampleWindowSupportsFiftyAndSixtyHertz)
{
	VelocityCalc::Params params = testParams();
	params.sliding_window = 5;
	const matrix::Vector3f expected_velocity(1.2f, -0.3f, 0.15f);
	const hrt_abstime fifty_hz_timestamps[] {1'000'000, 1'020'000, 1'040'000, 1'060'000, 1'080'000};
	const hrt_abstime sixty_hz_timestamps[] {2'000'000, 2'016'667, 2'033'333, 2'050'000, 2'066'667};

	for (const hrt_abstime *timestamps : {fifty_hz_timestamps, sixty_hz_timestamps}) {
		VelocityCalc estimator{};

		for (uint8_t sample = 0; sample < 5; ++sample) {
			const float time_s = static_cast<float>(timestamps[sample] - timestamps[0]) * 1e-6f;
			const matrix::Vector3f position = matrix::Vector3f(0.5f, -0.2f, 1.f) + expected_velocity * time_s;
			EXPECT_EQ(estimator.update(position, timestamps[sample], params), sample == 4);
		}

		for (uint8_t axis = 0; axis < 3; ++axis) {
			EXPECT_NEAR(estimator.velocity()(axis), expected_velocity(axis), 1e-5f);
		}
	}
}

/**
 * @brief 功能：验证单轴接受标志能区分水平跳点和正常深度样本。
 *
 * @param 无；先填满窗口，再只向x轴注入明显跳点。
 * @return 无；断言完整三轴样本被拒绝，但z轴样本仍被标记为接受。
 * @usage 由unit-velocityCalc测试程序自动执行，保证深度成对窗口复用实际z轴的筛选决定。
 */
TEST(VelocityCalcSlidingWindow, ReportsAcceptanceForEachAxis)
{
	VelocityCalc estimator{};
	VelocityCalc::Params params = testParams();
	params.outlier_min_gate = 0.05f;

	for (uint8_t sample = 0; sample < 4; ++sample) {
		const hrt_abstime timestamp = 3'000'000 + sample * 50'000;
		(void)estimator.update(matrix::Vector3f(sample * 0.05f, 0.f, sample * 0.01f), timestamp, params);
	}

	EXPECT_TRUE(estimator.update(matrix::Vector3f(10.f, 0.f, 0.04f), 3'200'000, params));
	EXPECT_FALSE(estimator.sample_accepted());
	EXPECT_FALSE(estimator.axis_sample_accepted(0));
	EXPECT_TRUE(estimator.axis_sample_accepted(1));
	EXPECT_TRUE(estimator.axis_sample_accepted(2));
	EXPECT_FALSE(estimator.axis_sample_accepted(3));
}

/**
 * @brief 功能：验证三个轴可以使用互不相同的物理采样时间独立更新并组合为有效速度。
 *
 * @param 无；测试中以 50 Hz 更新水平轴、20 Hz 更新深度轴。
 * @return 无；通过 GoogleTest 断言报告结果。
 * @usage 防止 RTK 水平位置与深度计异步时再次被强制绑定到同一控制周期或同一时间戳。
 */
TEST(VelocityCalcSlidingWindow, SupportsAsynchronousAxisTimestamps)
{
	VelocityCalc estimator{};
	VelocityCalc::Params params = testParams();
	params.sliding_window = 3;
	constexpr hrt_abstime origin = 4'000'000;

	for (uint8_t sample = 0; sample < 3; ++sample) {
		const hrt_abstime horizontal_timestamp = origin + sample * 20'000;
		const float horizontal_time = static_cast<float>(horizontal_timestamp - origin) * 1e-6f;
		EXPECT_EQ(estimator.updateAxis(0, 1.f + 2.f * horizontal_time, horizontal_timestamp, params), sample == 2);
		EXPECT_TRUE(estimator.axis_sample_accepted(0));
		EXPECT_EQ(estimator.updateAxis(1, -2.f - 3.f * horizontal_time, horizontal_timestamp, params), sample == 2);
		EXPECT_TRUE(estimator.axis_sample_accepted(1));

		const hrt_abstime depth_timestamp = origin + sample * 50'000;
		const float depth_time = static_cast<float>(depth_timestamp - origin) * 1e-6f;
		EXPECT_EQ(estimator.updateAxis(2, 0.5f + 0.4f * depth_time, depth_timestamp, params), sample == 2);
		EXPECT_TRUE(estimator.axis_sample_accepted(2));
	}

	EXPECT_TRUE(estimator.axisVelocityValid(0));
	EXPECT_TRUE(estimator.axisVelocityValid(1));
	EXPECT_TRUE(estimator.axisVelocityValid(2));
	EXPECT_NEAR(estimator.axisVelocity(0), 2.f, 1e-5f);
	EXPECT_NEAR(estimator.axisVelocity(1), -3.f, 1e-5f);
	EXPECT_NEAR(estimator.axisVelocity(2), 0.4f, 1e-5f);
}

/**
 * @brief 功能：验证相邻样本间隔超过 0.5 s 后滑窗失效并重新积累样本。
 *
 * @param 无；测试数据在函数内构造。
 * @return 无；通过 GoogleTest 断言报告结果。
 * @usage 由 unit-velocityCalc 测试程序自动执行。
 */
TEST(VelocityCalcSlidingWindow, ResetsAfterLongSampleGap)
{
	VelocityCalc estimator{};
	const VelocityCalc::Params params = testParams();

	for (uint8_t sample = 0; sample < 4; sample++) {
		const hrt_abstime timestamp = 1'000'000 + sample * 50'000;
		EXPECT_EQ(estimator.update(matrix::Vector3f(sample, 0.f, 0.f), timestamp, params), sample == 3);
	}

	EXPECT_FALSE(estimator.update(matrix::Vector3f(4.f, 0.f, 0.f), 2'000'000, params));
}

/**
 * @brief 功能：验证相同或倒退的时间戳不会被当成新的速度样本。
 *
 * @param 无；测试数据在函数内构造。
 * @return 无；通过 GoogleTest 断言报告结果。
 * @usage 由 unit-velocityCalc 测试程序自动执行。
 */
TEST(VelocityCalcSlidingWindow, RejectsNonMonotonicTimestamp)
{
	VelocityCalc estimator{};
	const VelocityCalc::Params params = testParams();

	EXPECT_FALSE(estimator.update(matrix::Vector3f{}, 1'000'000, params));
	EXPECT_FALSE(estimator.update(matrix::Vector3f(0.1f, 0.f, 0.f), 1'000'000, params));
	EXPECT_FALSE(estimator.update(matrix::Vector3f(0.2f, 0.f, 0.f), 1'050'000, params));
}

/**
 * @brief 功能：验证孤立位置跳点不会立即撤销上一帧有效速度。
 *
 * @param 无；测试先建立匀速窗口，再注入一个明显跳点。
 * @return 无；通过 GoogleTest 断言报告结果。
 * @usage 由 unit-velocityCalc 测试程序自动执行。
 */
TEST(VelocityCalcSlidingWindow, HoldsLastVelocityAfterSingleOutlier)
{
	VelocityCalc estimator{};
	VelocityCalc::Params params = testParams();
	params.outlier_min_gate = 0.05f;

	for (uint8_t sample = 0; sample < 4; sample++) {
		const hrt_abstime timestamp = 1'000'000 + sample * 50'000;
		const matrix::Vector3f position(sample * 0.05f, 0.f, 0.f);
		EXPECT_EQ(estimator.update(position, timestamp, params), sample == 3);
	}

	const matrix::Vector3f velocity_before_outlier = estimator.velocity();
	EXPECT_TRUE(estimator.update(matrix::Vector3f(10.f, 0.f, 0.f), 1'200'000, params));
	EXPECT_FALSE(estimator.velocity_updated());
	EXPECT_FALSE(estimator.sample_accepted());

	for (uint8_t axis = 0; axis < 3; axis++) {
		EXPECT_NEAR(estimator.velocity()(axis), velocity_before_outlier(axis), 1e-6f);
	}

	// 下一帧回到匀速轨迹后必须生成新速度，不能继续把缓存有效误判成“没有新测量”。
	EXPECT_TRUE(estimator.update(matrix::Vector3f(0.25f, 0.f, 0.f), 1'250'000, params));
	EXPECT_TRUE(estimator.velocity_updated());
	EXPECT_TRUE(estimator.sample_accepted());
}

/**
 * @brief 功能：验证连续跳点达到内部阈值后撤销缓存速度有效性。
 *
 * @param 无；测试先建立匀速窗口，再连续注入三个明显跳点。
 * @return 无；通过 GoogleTest 断言报告结果。
 * @usage 由 unit-velocityCalc 测试程序自动执行。
 */
TEST(VelocityCalcSlidingWindow, InvalidatesAfterConsecutiveOutliers)
{
	VelocityCalc estimator{};
	VelocityCalc::Params params = testParams();
	params.outlier_min_gate = 0.05f;

	for (uint8_t sample = 0; sample < 4; sample++) {
		const hrt_abstime timestamp = 1'000'000 + sample * 50'000;
		const matrix::Vector3f position(sample * 0.05f, 0.f, 0.f);
		(void)estimator.update(position, timestamp, params);
	}

	EXPECT_TRUE(estimator.update(matrix::Vector3f(10.f, 0.f, 0.f), 1'200'000, params));
	EXPECT_TRUE(estimator.update(matrix::Vector3f(10.f, 0.f, 0.f), 1'250'000, params));
	EXPECT_FALSE(estimator.update(matrix::Vector3f(10.f, 0.f, 0.f), 1'300'000, params));
}
