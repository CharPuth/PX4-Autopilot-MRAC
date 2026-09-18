#include <gtest/gtest.h>

#include "DepthMRAC.hpp"
#include "SpeedMRAC.hpp"

namespace
{
hrt_abstime g_test_time_us{1'000'000}; ///< 单元测试控制的HRT时间，单位us。

/**
 * @brief 构造允许明显参数变化的深度MRAC测试参数。
 *
 * @param 无。
 * @return 无死区、宽限幅且六个学习率均为1的深度自适应参数。
 * @usage 深度采样时基测试使用，避免默认投影或变化率限幅掩盖参数更新。
 */
DepthAdpParams depthTestParams()
{
	DepthAdpParams params{};
	params.omega = 2.f;
	params.zeta = 1.f;
	params.h_q_velocity = 1.f;
	params.h_Lambda_min = 0.1f;
	params.h_Lambda_max = 10.f;
	params.h_Lambda_dot_max = 100.f;
	params.h_Theta_max = 1000.f;
	params.h_Theta_dot_max = 100.f;
	params.h_err_deadzone = 0.f;
	params.h_adaptive_enable = 1.f;
	params.freeze_adaptation_on_large_residual = 0.f;

	for (int i = 0; i < 6; ++i) {
		params.Gamma_diag(i) = 1.f;
	}

	return params;
}

/**
 * @brief 构造允许明显参数变化的速度MRAC测试参数。
 *
 * @param 无。
 * @return 无死区、宽限幅且六个学习率均为1的速度自适应参数。
 * @usage 速度采样时基测试使用，避免默认投影或变化率限幅掩盖参数更新。
 */
AdpParams speedTestParams()
{
	AdpParams params{};
	params.lambda = 2.f;
	params.v_Lambda_min = 0.1f;
	params.v_Lambda_max = 10.f;
	params.v_Lambda_dot_max = 100.f;
	params.v_Theta_max = 1000.f;
	params.v_Theta_dot_max = 100.f;
	params.v_err_deadzone = 0.f;
	params.v_adaptive_enable = 1.f;
	params.freeze_adaptation_on_large_residual = 0.f;

	for (int i = 0; i < 6; ++i) {
		params.Gamma_diag(i) = 1.f;
	}

	return params;
}
} // namespace

extern "C" {
	/**
	 * @brief 返回单元测试显式控制的HRT时间。
	 *
	 * @param 无。
	 * @return 当前测试时间，单位us。
	 * @usage timer.cpp和MRAC reset()/update()通过该桩函数获得确定性控制周期。
	 */
	hrt_abstime hrt_absolute_time()
	{
		return g_test_time_us;
	}
}

/**
 * @brief 功能：验证DepthMRAC每次复位都恢复配置的HY_D_G1对应系数初值。
 *
 * @param 无；依次使用两个不同的线性垂向速度系数初值调用reset()。
 * @return 无；断言自适应向量Theta_0等于最近一次传入的初值。
 * @usage 由unit-mracSampleTiming测试程序自动执行，防止控制中断复位后丢失HY_D_G1_INITIAL。
 */
TEST(MRACSampleTiming, DepthResetRestoresConfiguredG1Initial)
{
	g_test_time_us = 900'000;
	DepthMRAC controller{};
	controller.reset(0.f, 0.f, 0.f, -0.3f, 0.f);
	EXPECT_FLOAT_EQ(controller.get_adaptive_parameters()(1), -0.3f);

	constexpr float configured_g1_initial = 0.12f;
	controller.reset(0.f, 0.f, 0.f, configured_g1_initial, 0.f);
	EXPECT_FLOAT_EQ(controller.get_adaptive_parameters()(1), configured_g1_initial);
}

/**
 * @brief 功能：验证DepthMRAC每次复位都恢复配置的HY_D_G3对应系数初值。
 *
 * @param 无；依次使用两个不同的二次前向速度系数初值调用reset()。
 * @return 无；断言自适应向量Theta_2等于最近一次传入的初值。
 * @usage 由unit-mracSampleTiming测试程序自动执行，防止控制中断复位后丢失HY_D_G3_INITIAL。
 */
TEST(MRACSampleTiming, DepthResetRestoresConfiguredG3Initial)
{
	g_test_time_us = 900'000;
	DepthMRAC controller{};
	controller.reset(0.f, 0.f, 0.f, 0.f, 0.75f);
	EXPECT_FLOAT_EQ(controller.get_adaptive_parameters()(3), 0.75f);

	constexpr float configured_g3_initial = -0.5f;
	controller.reset(0.f, 0.f, 0.f, 0.f, configured_g3_initial);
	EXPECT_FLOAT_EQ(controller.get_adaptive_parameters()(3), configured_g3_initial);
}

/**
 * @brief 功能：验证深度MRAC无新测量时冻结参数，但参考模型仍按100Hz推进。
 *
 * @param 无；测试数据在函数内构造。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 由unit-mracSampleTiming测试程序自动执行。
 */
TEST(MRACSampleTiming, DepthParametersUseOnlyMeasurementInterval)
{
	g_test_time_us = 1'000'000;
	DepthMRAC controller{};
	const DepthAdpParams params = depthTestParams();
	controller.reset(0.f, 0.f, 0.f, params.h_g1_initial, params.h_g3_initial);
	const matrix::Vector<float, 6> initial_parameters = controller.get_adaptive_parameters();

	for (int cycle = 0; cycle < 2; ++cycle) {
		g_test_time_us += 10'000;
		(void)controller.update(0.8f, 0.2f, 0.1f, 0.5f, 0.1f, 0.f, 1.f,
					3.f, 0.f, params, -100.f, 100.f, 1.f, 0.f, 0.f, 0.5f, 0.1f, true);
	}

	for (int i = 0; i < 6; ++i) {
		EXPECT_FLOAT_EQ(controller.get_adaptive_parameters()(i), initial_parameters(i));
		EXPECT_FLOAT_EQ(controller.get_theta_dot()(i), 0.f);
	}

	EXPECT_GT(controller.get_reference_value(), 0.f);

	g_test_time_us += 10'000;
	(void)controller.update(0.8f, 0.2f, 0.1f, 0.5f, 0.1f, 0.f, 1.f,
				3.f, 0.f, params, -100.f, 100.f, 1.f, 0.f, 0.02f, 0.5f, 0.1f, true);

	const matrix::Vector<float, 6> depth_parameter_change =
		controller.get_adaptive_parameters() - initial_parameters;
	EXPECT_GT(depth_parameter_change.norm(), 0.f);
	EXPECT_GT(controller.get_theta_dot().norm(), 0.f);
}

/**
 * @brief 功能：验证速度MRAC仅按有效测量间隔积分，并拒绝过大的自适应步长。
 *
 * @param 无；测试数据在函数内构造。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 由unit-mracSampleTiming测试程序自动执行。
 */
TEST(MRACSampleTiming, SpeedParametersFreezeWithoutValidMeasurementInterval)
{
	g_test_time_us = 2'000'000;
	SpeedMRAC controller{};
	const AdpParams params = speedTestParams();
	controller.reset(0.f);
	const matrix::Vector<float, 6> initial_parameters = controller.get_adaptive_parameters();

	g_test_time_us += 10'000;
	(void)controller.update(0.5f, 0.2f, 0.1f, 0.f, 1.f, 3.f, params,
				-100.f, 100.f, 1.f, 0.f, 0.f);

	for (int i = 0; i < 6; ++i) {
		EXPECT_FLOAT_EQ(controller.get_adaptive_parameters()(i), initial_parameters(i));
	}

	EXPECT_GT(controller.get_reference_value(), 0.f);

	g_test_time_us += 10'000;
	(void)controller.update(0.5f, 0.2f, 0.1f, 0.f, 1.f, 3.f, params,
				-100.f, 100.f, 1.f, 0.f, 0.02f);
	const matrix::Vector<float, 6> parameters_after_valid_sample = controller.get_adaptive_parameters();
	const matrix::Vector<float, 6> speed_parameter_change = parameters_after_valid_sample - initial_parameters;
	EXPECT_GT(speed_parameter_change.norm(), 0.f);
	const matrix::Vector<float, 6> latest_valid_theta_dot = controller.get_theta_dot();

	// 无新样本时参数冻结，但低频遥测继续保留最近一次有效样本真正使用的导数。
	g_test_time_us += 10'000;
	(void)controller.update(0.5f, 0.2f, 0.1f, 0.f, 1.f, 3.f, params,
				-100.f, 100.f, 1.f, 0.f, 0.f);

	for (int i = 0; i < 6; ++i) {
		EXPECT_FLOAT_EQ(controller.get_adaptive_parameters()(i), parameters_after_valid_sample(i));
		EXPECT_FLOAT_EQ(controller.get_theta_dot()(i), latest_valid_theta_dot(i));
	}

	g_test_time_us += 10'000;
	(void)controller.update(0.5f, 0.2f, 0.1f, 0.f, 1.f, 3.f, params,
				-100.f, 100.f, 1.f, 0.f, 0.1f);
	const matrix::Vector<float, 6> parameters_at_maximum_interval = controller.get_adaptive_parameters();
	const matrix::Vector<float, 6> maximum_interval_change =
		parameters_at_maximum_interval - parameters_after_valid_sample;
	EXPECT_GT(maximum_interval_change.norm(), 0.f);

	g_test_time_us += 10'000;
	(void)controller.update(0.5f, 0.2f, 0.1f, 0.f, 1.f, 3.f, params,
				-100.f, 100.f, 1.f, 0.f, 0.100001f);

	for (int i = 0; i < 6; ++i) {
		EXPECT_FLOAT_EQ(controller.get_adaptive_parameters()(i), parameters_at_maximum_interval(i));
		EXPECT_FLOAT_EQ(controller.get_theta_dot()(i), 0.f);
	}
}

/**
 * @brief 功能：验证参数增量由动捕采样间隔决定，而不是由100Hz控制周期决定。
 *
 * @param 无；两个控制器使用相同控制周期和状态，只改变自适应采样间隔。
 * @return 无；通过GoogleTest断言报告结果。
 * @usage 由unit-mracSampleTiming测试程序自动执行。
 */
TEST(MRACSampleTiming, ParameterIncrementScalesWithMeasurementInterval)
{
	g_test_time_us = 3'000'000;
	DepthMRAC short_interval_controller{};
	DepthMRAC long_interval_controller{};
	const DepthAdpParams params = depthTestParams();
	short_interval_controller.reset(0.f, 0.f, 0.f, params.h_g1_initial, params.h_g3_initial);
	long_interval_controller.reset(0.f, 0.f, 0.f, params.h_g1_initial, params.h_g3_initial);
	const matrix::Vector<float, 6> initial_parameters = short_interval_controller.get_adaptive_parameters();

	g_test_time_us += 10'000;
	(void)short_interval_controller.update(0.8f, 0.2f, 0.1f, 0.5f, 0.1f, 0.f, 1.f,
					       3.f, 0.f, params, -100.f, 100.f, 1.f, 0.f, 0.01f, 0.5f, 0.1f, true);
	(void)long_interval_controller.update(0.8f, 0.2f, 0.1f, 0.5f, 0.1f, 0.f, 1.f,
					      3.f, 0.f, params, -100.f, 100.f, 1.f, 0.f, 0.05f, 0.5f, 0.1f, true);

	const matrix::Vector<float, 6> short_increment =
		short_interval_controller.get_adaptive_parameters() - initial_parameters;
	const matrix::Vector<float, 6> long_increment =
		long_interval_controller.get_adaptive_parameters() - initial_parameters;
	EXPECT_GT(short_increment.norm(), 0.f);
	EXPECT_NEAR(long_increment.norm(), 5.f * short_increment.norm(), 1e-6f);
}

/**
 * @brief 功能：验证深度MRAC的q_v默认值保持原Q=I，减小q_v能降低速度误差权重并改变冲突误差下的更新方向。
 *
 * @param 无；构造位置误差为正、速度误差为负的单次自适应更新。
 * @return 无；断言默认权重和q_v=0.2时的常值参数导数等于Lyapunov解析结果。
 * @usage 由unit-mracSampleTiming测试程序自动执行，防止Q权重公式或默认兼容性回归。
 */
TEST(MRACSampleTiming, DepthVelocityQWeightReducesVelocityErrorInfluence)
{
	DepthAdpParams identity_q_params = depthTestParams();
	identity_q_params.zeta = 0.9f;
	identity_q_params.Gamma_diag.setZero();
	identity_q_params.Gamma_diag(5) = 1.f; // 只观察常值回归量，避免带符号phi混入导数方向。
	DepthAdpParams reduced_velocity_q_params = identity_q_params;
	reduced_velocity_q_params.h_q_velocity = 0.2f;

	DepthMRAC identity_q_controller{};
	DepthMRAC reduced_velocity_q_controller{};
	g_test_time_us = 4'000'000;
	identity_q_controller.reset(0.f, 0.f, 0.f, identity_q_params.h_g1_initial, identity_q_params.h_g3_initial);
	reduced_velocity_q_controller.reset(0.f, 0.f, 0.f, reduced_velocity_q_params.h_g1_initial,
					    reduced_velocity_q_params.h_g3_initial);

	g_test_time_us += 10'000;
	constexpr float position_error = 0.04f;
	constexpr float velocity_error = -0.05f;
	constexpr float vehicle_mass = 1.0f;
	(void)identity_q_controller.update(0.f, 0.f, 0.f, position_error, velocity_error, 0.f, 0.f,
					   vehicle_mass, 0.f, identity_q_params, -100.f, 100.f, 0.f, 0.f, 0.01f,
					   position_error, velocity_error, true);
	(void)reduced_velocity_q_controller.update(0.f, 0.f, 0.f, position_error, velocity_error, 0.f, 0.f,
			vehicle_mass, 0.f, reduced_velocity_q_params, -100.f, 100.f, 0.f, 0.f, 0.01f,
			position_error, velocity_error, true);

	constexpr float p12 = 0.125f;
	constexpr float identity_q_p22 = 1.25f / 7.2f;
	constexpr float reduced_velocity_q_p22 = 0.45f / 7.2f;
	const float expected_identity_q_dot = p12 * position_error + identity_q_p22 * velocity_error;
	const float expected_reduced_velocity_q_dot = p12 * position_error + reduced_velocity_q_p22 * velocity_error;

	EXPECT_NEAR(identity_q_controller.get_theta_dot()(5), expected_identity_q_dot, 1e-6f);
	EXPECT_NEAR(reduced_velocity_q_controller.get_theta_dot()(5), expected_reduced_velocity_q_dot, 1e-6f);
	EXPECT_LT(identity_q_controller.get_theta_dot()(5), 0.f);
	EXPECT_GT(reduced_velocity_q_controller.get_theta_dot()(5), 0.f);
}

/**
 * @brief 功能：验证深度自适应律使用同相位位置/速度误差，并在成对滑窗预热期间冻结参数。
 *
 * @param 无；两个控制器使用相同状态，一个提供有效同相位误差，另一个声明同相位误差无效。
 * @return 无；断言有效控制器只响应位置误差，无效控制器的参数导数保持为零。
 * @usage 由unit-mracSampleTiming测试程序自动执行，防止重新混用当前位置和滞后速度误差。
 */
TEST(MRACSampleTiming, DepthAdaptationRequiresAlignedStateError)
{
	DepthAdpParams params = depthTestParams();
	params.zeta = 0.9f;
	params.Gamma_diag.setZero();
	params.Gamma_diag(5) = 1.f; // 只观察常值回归量，使导数直接等于 Lyapunov 误差项。

	DepthMRAC matched_controller{};
	DepthMRAC warming_controller{};
	g_test_time_us = 5'000'000;
	matched_controller.reset(0.f, 0.f, 0.f, params.h_g1_initial, params.h_g3_initial);
	warming_controller.reset(0.f, 0.f, 0.f, params.h_g1_initial, params.h_g3_initial);

	g_test_time_us += 10'000;
	constexpr float aligned_position_error = 0.04f;
	constexpr float aligned_velocity_error = 0.f;
	(void)matched_controller.update(0.f, 0.f, 0.f, 0.04f, -0.05f, 0.f, 0.f,
					3.f, 0.f, params, -100.f, 100.f, 0.f, 0.f, 0.01f,
					aligned_position_error, aligned_velocity_error, true);
	(void)warming_controller.update(0.f, 0.f, 0.f, 0.04f, -0.05f, 0.f, 0.f,
					3.f, 0.f, params, -100.f, 100.f, 0.f, 0.f, 0.01f,
					NAN, NAN, false);

	constexpr float expected_constant_parameter_dot = (1.f / (2.f * 2.f * 2.f)) * 0.04f / 3.f;
	EXPECT_NEAR(matched_controller.get_theta_dot()(5), expected_constant_parameter_dot, 1e-6f);
	EXPECT_FLOAT_EQ(warming_controller.get_theta_dot()(5), 0.f);
}
