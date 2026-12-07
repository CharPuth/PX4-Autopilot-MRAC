/****************************************************************************
 *
 *   Copyright (C) 2021 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include <gtest/gtest.h>
#include <array>

#include <parameters/param.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_servos.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_test.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>

#include "mixer_module.hpp"

#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
#define PARAM_PREFIX "PWM_MAIN"
#else
#define PARAM_PREFIX "HIL_ACT"
#endif

static constexpr int MAX_NUM_OUTPUTS = 8;
static constexpr int DISARMED_VALUE = 900;
static constexpr int FAILSAFE_VALUE = 800;
static constexpr int MIN_VALUE = 1000;
static constexpr int MAX_VALUE = 2000;

class MixerModuleTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
	}

	int update(MixingOutput &mixing_output)
	{
		mixing_output.update();
		// make sure output_limit switches to ON (if outputs enabled)
		px4_usleep(50000 * 2);
		mixing_output.update();
		mixing_output.update();
		return 3; // expected number of output updates
	}

};

class OutputModuleTest : public OutputModuleInterface
{
public:
	OutputModuleTest() : OutputModuleInterface(MODULE_NAME, px4::wq_configurations::hp_default) {};

	void Run() override
	{
		was_scheduled = true;
	}

	bool updateOutputs(bool stop_motors, uint16_t outputs_[MAX_ACTUATORS],
			   unsigned num_outputs_, unsigned num_control_groups_updated) override
	{
		memcpy(outputs, outputs_, sizeof(outputs));
		num_outputs = num_outputs_;
		++num_updates;
		return true;
	}

	void mixerChanged() override
	{
		mixer_changed = true;
	}

	void configureFunctions(const std::array<int32_t, MAX_NUM_OUTPUTS> &functions)
	{
		for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
			char buffer[17];

			snprintf(buffer, sizeof(buffer), "%s_FUNC%u", PARAM_PREFIX, i + 1);
			param_set(param_find(buffer), &functions[i]);
		}

		updateParams();
	}

	/** 功能：模拟输出驱动收到参数通知后刷新父子参数对象。
	 * 输入输出参数：无输入；收到通知并完成刷新返回 true。
	 * 用法：主机测试显式调用；不模拟 PX4IO 硬件、工作队列或解锁门控。
	 */
	bool processParameterUpdate()
	{
		parameter_update_s update{};

		if (_parameter_update_sub.update(&update)) {
			updateParams();
			return true;
		}

		return false;
	}

	void sendMotors(const std::array<float, actuator_motors_s::NUM_CONTROLS> &motors, uint16_t reversible = 0)
	{
		actuator_motors_s actuator_motors{};
		actuator_motors.timestamp = hrt_absolute_time();
		actuator_motors.reversible_flags = reversible;

		for (unsigned i = 0; i < motors.size(); ++i) {
			actuator_motors.control[i] = motors[i];
		}

		_actuator_motors_pub.publish(actuator_motors);
	}

	void sendServos(const std::array<float, actuator_servos_s::NUM_CONTROLS> &servos)
	{
		actuator_servos_s actuator_servos{};
		actuator_servos.timestamp = hrt_absolute_time();

		for (unsigned i = 0; i < servos.size(); ++i) {
			actuator_servos.control[i] = servos[i];
		}

		_actuator_servos_pub.publish(actuator_servos);
	}

	/** 功能：发布一条标准或自定义电机测试命令。
	 * 输入输出参数：function 为输出功能号；value 为测试值；release_control 选择释放；timeout_ms 为超时毫秒数。
	 * 用法：主机测试显式驱动 ActuatorTest，默认超时 0 保持原有测试行为；无返回值。
	 */
	void sendActuatorMotorTest(int function, float value, bool release_control, uint32_t timeout_ms = 0)
	{
		actuator_test_s actuator_test{};
		actuator_test.timestamp = hrt_absolute_time();
		actuator_test.function = function;
		actuator_test.value = value;
		actuator_test.action = release_control ? actuator_test_s::ACTION_RELEASE_CONTROL : actuator_test_s::ACTION_DO_CONTROL;
		actuator_test.timeout_ms = timeout_ms;
		_actuator_test_pub.publish(actuator_test);
	}

	void sendActuatorArmed(bool armed, bool force_failsafe = false, bool manual_lockdown = false, bool prearm = false)
	{
		actuator_armed_s actuator_armed{};
		actuator_armed.timestamp = hrt_absolute_time();
		actuator_armed.armed = armed;
		actuator_armed.force_failsafe = force_failsafe;
		actuator_armed.manual_lockdown = manual_lockdown;
		actuator_armed.prearmed = prearm;
		_actuator_armed_pub.publish(actuator_armed);
	}

	void reset()
	{
		memset(outputs, 0, sizeof(outputs));
		num_outputs = 0;
		num_updates = 0;
		mixer_changed = false;
	}

	uint16_t outputs[MAX_ACTUATORS] {};
	int num_outputs{0};
	int num_updates{0};
	bool was_scheduled{false};
	bool mixer_changed{false};

private:
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)}; ///< 测试用独立订阅，不限频以避免依赖墙钟等待。
	uORB::Publication<actuator_test_s> _actuator_test_pub{ORB_ID(actuator_test)};
	uORB::Publication<actuator_motors_s> _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<actuator_servos_s> _actuator_servos_pub{ORB_ID(actuator_servos)};
	uORB::Publication<actuator_armed_s> _actuator_armed_pub{ORB_ID(actuator_armed)};
};

TEST_F(MixerModuleTest, basic)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE);
	mixing_output.setAllFailsafeValues(FAILSAFE_VALUE);
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);
	EXPECT_EQ(test_module.num_updates, 0);

	// all functions disabled: expect to get one single update to process disabling the output signal
	mixing_output.update();
	mixing_output.updateSubscriptions(false);
	mixing_output.update();
	EXPECT_EQ(test_module.num_updates, 1);
	mixing_output.update();
	mixing_output.updateSubscriptions(false);
	mixing_output.update();
	EXPECT_EQ(test_module.num_updates, 1);
	test_module.reset();

	// configure motor, ensure all still disarmed
	test_module.configureFunctions({(int)OutputFunction::Motor1});
	mixing_output.updateSubscriptions(false);
	EXPECT_TRUE(test_module.mixer_changed);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < test_module.num_outputs; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	// send motors -> still disarmed
	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	test_module.configureFunctions({
		0,
		(int)OutputFunction::Motor3,
		(int)OutputFunction::Motor1,
		(int)OutputFunction::Motor5});

	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < test_module.num_outputs; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();


	// actuator test
	test_module.sendActuatorMotorTest((int)OutputFunction::Motor5, 1.f, false);
	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < test_module.num_outputs; ++i) {
		if (i == 3) {
			EXPECT_EQ(test_module.outputs[i], MAX_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// stop
	test_module.sendActuatorMotorTest((int)OutputFunction::Motor5, 0.f, true);
	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < test_module.num_outputs; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	EXPECT_FALSE(test_module.was_scheduled);
}

TEST_F(MixerModuleTest, arming)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({
		0,
		(int)OutputFunction::Motor3,
		(int)OutputFunction::Motor1,
		(int)OutputFunction::Motor5,
		(int)OutputFunction::Servo3});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE);
	mixing_output.setAllFailsafeValues(FAILSAFE_VALUE);
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);

	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	test_module.sendActuatorArmed(false);

	// ensure all disarmed
	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	// arming
	test_module.sendMotors({0.5f, 1.f, 0.1f, 0.2f, 1.f, 1.f, 1.f, 1.f});
	test_module.sendActuatorArmed(true);

	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i == 1) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.1f + MIN_VALUE);

		} else if (i == 2) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.5f + MIN_VALUE);

		} else if (i == 3) {
			EXPECT_EQ(test_module.outputs[i], MAX_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// update motors
	test_module.sendMotors({0.9f, 1.f, 0.24f, 0.2f, 0.f, 1.f, 1.f, 1.f});
	mixing_output.updateSubscriptions(false);
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i == 1) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.24f + MIN_VALUE);

		} else if (i == 2) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.9f + MIN_VALUE);

		} else if (i == 3) {
			EXPECT_EQ(test_module.outputs[i], MIN_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// failsafe
	test_module.sendActuatorArmed(true, true);
	test_module.sendMotors({0.5f, 1.f, 0.1f, 0.2f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		EXPECT_EQ(test_module.outputs[i], FAILSAFE_VALUE);
	}

	test_module.reset();

	// restore
	test_module.sendActuatorArmed(true, false);
	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i >= 1 && i <= 3) {
			EXPECT_EQ(test_module.outputs[i], MAX_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// manual lockdown
	test_module.sendActuatorArmed(true, false, true);
	test_module.sendMotors({0.5f, 1.f, 0.1f, 0.2f, 1.f, 1.f, 1.f, 1.f});
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	// restore
	test_module.sendActuatorArmed(true, false);
	test_module.sendMotors({0.f, 0.f, 0.f, 0.f, 0.f, 1.f, 1.f, 1.f});
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i >= 1 && i <= 3) {
			EXPECT_EQ(test_module.outputs[i], MIN_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// set motor 5 reversible: expect output to be in center when commanding to 0
	test_module.sendActuatorArmed(true, false);
	test_module.sendMotors({0.f, 0.f, 0.f, 0.f, 0.f, 1.f, 1.f, 1.f}, 1u << 4);
	mixing_output.update();
	EXPECT_EQ(mixing_output.reversibleOutputs(), 1u << 3);

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i == 1) {
			EXPECT_EQ(test_module.outputs[i], MIN_VALUE);

		} else if (i == 2) {
			EXPECT_EQ(test_module.outputs[i], MIN_VALUE);

		} else if (i == 3) {
			EXPECT_EQ(test_module.outputs[i], (MAX_VALUE - MIN_VALUE) * 0.5f + MIN_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	// disarm
	test_module.sendActuatorArmed(false);
	test_module.sendMotors({0.f, 0.f, 0.f, 0.f, 0.f, 1.f, 1.f, 1.f}, 1u << 4);
	mixing_output.update();

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
	}

	test_module.reset();

	EXPECT_FALSE(test_module.was_scheduled);
}

/** 功能：验证 PF7 占位电机在正常、预解锁和解锁状态始终停机，同时保持 PF8/PF9 折叠输出语义。
 * 输入输出参数：由 GTest 提供测试环境；输出为断言结果。
 * 用法：运行 functional-mixer_module_tests；测试参数和脉宽由主机模拟，不触碰真实执行器。
 */
TEST_F(MixerModuleTest, HydroTailMotorNormalControlStaysStopped)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({(int)OutputFunction::Hydro_Tail_Motor,
					(int)OutputFunction::Hydro_Wing_Fold,
					(int)OutputFunction::Hydro_Hydrofoil_Fold});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};
	// 测试中固定模拟脉宽；生产驱动不调用 setAllMin/MaxValues，保留参数在线刷新句柄。
	mixing_output.setAllDisarmedValues(1500);
	mixing_output.disarmedValue(0) = 1000;
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);
	mixing_output.setAllFailsafeValues(UINT16_MAX); // 使用各自函数的默认 failsafe，尾电机应回退 DIS。
	mixing_output.updateSubscriptions(false);

	uORB::Publication<hydro_fold_setpoint_s> fold_pub{ORB_ID(hydro_fold_setpoint)};
	hydro_fold_setpoint_s fold{};
	fold.active = true;
	fold.wing_fold = 0.2f;
	fold.hydrofoil_fold = -0.2f;

	for (int state = 0; state < 3; ++state) {
		// state 0=未解锁，1=仅预解锁，2=解锁；电机不得跟随任何其它执行器指令。
		fold.timestamp = hrt_absolute_time();
		fold_pub.publish(fold);
		test_module.sendMotors({1.f, 1.f, 1.f});
		test_module.sendServos({1.f, 1.f, 1.f});
		test_module.sendActuatorArmed(state == 2, false, false, state == 1);
		mixing_output.update();
		EXPECT_EQ(test_module.outputs[0], 1000);
		EXPECT_EQ(test_module.outputs[1], state == 0 ? 1500 : 1600);
		EXPECT_EQ(test_module.outputs[2], state == 0 ? 1500 : 1400);
	}

	test_module.sendActuatorArmed(true, true);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], 1000);

	test_module.sendActuatorArmed(true, false, true);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], 1000);
	test_module.sendActuatorArmed(false);
	mixing_output.update();

	FunctionHydroTailMotor provider;
	EXPECT_FALSE(provider.allowPrearmControl());
	EXPECT_TRUE(isnan(provider.value(OutputFunction::Hydro_Tail_Motor)));
}

/** 功能：验证尾电机测试油门 0/0.5/1 对应 MIN/中点/MAX，异常命令回退停机而非半油门。
 * 输入输出参数：由 GTest 提供测试环境；输出为断言结果。
 * 用法：运行 functional-mixer_module_tests；仅走测试覆盖路径，不增加正常控制源。
 */
TEST_F(MixerModuleTest, HydroTailMotorTestThrottleRange)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({(int)OutputFunction::Hydro_Tail_Motor});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE); // 与 MIN 区分，验证无效值确实回退 DIS。
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);
	test_module.sendActuatorArmed(false);
	mixing_output.updateSubscriptions(false);
	mixing_output.update();

	const float throttle[] {0.f, 0.25f, 0.5f, 1.f, NAN, INFINITY, -INFINITY, -0.01f, 1.01f};
	const uint16_t expected[] {1000, 1250, 1500, 2000, DISARMED_VALUE, DISARMED_VALUE, DISARMED_VALUE,
				   DISARMED_VALUE, DISARMED_VALUE
				  };

	for (unsigned i = 0; i < sizeof(throttle) / sizeof(throttle[0]); ++i) {
		test_module.sendActuatorMotorTest((int)OutputFunction::Hydro_Tail_Motor, throttle[i], false, 3000);
		mixing_output.update();
		EXPECT_EQ(test_module.outputs[0], expected[i]) << "test index " << i;
	}

	test_module.sendActuatorMotorTest((int)OutputFunction::Hydro_Tail_Motor, 0.f, true);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], DISARMED_VALUE);
}

/** 功能：验证尾电机测试释放、超时、解锁和安全门控都不能留下测试油门。
 * 输入输出参数：由 GTest 提供测试环境；输出为断言结果。
 * 用法：运行 functional-mixer_module_tests；覆盖 MixingOutput/ActuatorTest 软件链路，不等同实机测试。
 */
TEST_F(MixerModuleTest, HydroTailMotorTestSafetyAndTimeout)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({(int)OutputFunction::Hydro_Tail_Motor});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE);
	mixing_output.setAllFailsafeValues(UINT16_MAX);
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);
	test_module.sendActuatorArmed(false);
	mixing_output.updateSubscriptions(false);
	mixing_output.update();

	test_module.sendActuatorMotorTest((int)OutputFunction::Hydro_Tail_Motor, 0.5f, false, 20);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], 1500);
	px4_usleep(30000);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], DISARMED_VALUE);

	test_module.sendActuatorMotorTest((int)OutputFunction::Hydro_Tail_Motor, 0.5f, false, 3000);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], 1500);
	test_module.sendActuatorArmed(true);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], DISARMED_VALUE); // 已解锁时，测试指令不得覆盖正常停机接口。

	test_module.sendActuatorArmed(false, true);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], DISARMED_VALUE);
	test_module.sendActuatorArmed(false, false, true);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], DISARMED_VALUE);
	test_module.sendActuatorMotorTest((int)OutputFunction::Hydro_Tail_Motor, 0.f, true);
	test_module.sendActuatorArmed(false);
	mixing_output.update();
	EXPECT_EQ(test_module.outputs[0], DISARMED_VALUE);
}

TEST_F(MixerModuleTest, prearm)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({
		(int)OutputFunction::Motor1,
		(int)OutputFunction::Servo1});
	MixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};
	mixing_output.setAllDisarmedValues(DISARMED_VALUE);
	mixing_output.setAllFailsafeValues(FAILSAFE_VALUE);
	mixing_output.setAllMinValues(MIN_VALUE);
	mixing_output.setAllMaxValues(MAX_VALUE);

	test_module.sendMotors({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	test_module.sendServos({1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f, 1.f});
	test_module.sendActuatorArmed(false, false, false, true);

	// ensure all disarmed, except the servo
	mixing_output.updateSubscriptions(false);
	EXPECT_EQ(test_module.num_updates, update(mixing_output));
	EXPECT_EQ(test_module.num_outputs, MAX_NUM_OUTPUTS);

	for (int i = 0; i < MAX_NUM_OUTPUTS; ++i) {
		if (i == 1) {
			EXPECT_EQ(test_module.outputs[i], MAX_VALUE);

		} else {
			EXPECT_EQ(test_module.outputs[i], DISARMED_VALUE);
		}
	}

	test_module.reset();

	EXPECT_FALSE(test_module.was_scheduled);
}

class TestMixingOutput : public MixingOutput
{
public:
	TestMixingOutput(const char *param_prefix, uint8_t max_num_outputs, OutputModuleInterface &interface,
			 SchedulingPolicy scheduling_policy,
			 bool support_esc_calibration, bool ramp_up = true)
		: MixingOutput(param_prefix, max_num_outputs, interface, scheduling_policy, support_esc_calibration, ramp_up)
	{};
	uint16_t output_limit_calc_single(int i, float value) const { return MixingOutput::output_limit_calc_single(i, value); }
};

/** 功能：模拟 MAIN2，验证参数通知经父模块传播后连续 MIN/MAX 修改更新缓存和脉宽映射。
 * 输入输出参数：由 GTest 提供测试环境；断言结果为输出。
 * 用法：运行 functional-mixer_module_tests；只覆盖软件链路，不等同于 PX4IO 板上复现。
 */
TEST_F(MixerModuleTest, LiveRangeParameterUpdates)
{
	OutputModuleTest test_module;
	// SITL 的 PWM_MAIN 仅有仿真功能映射，故使用仅测试构建启用的独立脉宽参数组。
	const param_t min_handle = param_find("MIX_TEST_MIN2");
	const param_t max_handle = param_find("MIX_TEST_MAX2");
	const param_t reverse_handle = param_find("MIX_TEST_REV");
	ASSERT_NE(min_handle, PARAM_INVALID);
	ASSERT_NE(max_handle, PARAM_INVALID);
	ASSERT_NE(reverse_handle, PARAM_INVALID);
	int32_t saved_min = 0;
	int32_t saved_max = 0;
	int32_t saved_reverse = 0;
	ASSERT_EQ(param_get(min_handle, &saved_min), 0);
	ASSERT_EQ(param_get(max_handle, &saved_max), 0);
	ASSERT_EQ(param_get(reverse_handle, &saved_reverse), 0);

	int32_t minimum = 1400;
	int32_t maximum = 1600;
	const int32_t reverse = 0;
	EXPECT_EQ(param_set(min_handle, &minimum), 0);
	EXPECT_EQ(param_set(max_handle, &maximum), 0);
	EXPECT_EQ(param_set(reverse_handle, &reverse), 0);
	TestMixingOutput mixing_output{"MIX_TEST", MAX_NUM_OUTPUTS, test_module,
				       MixingOutput::SchedulingPolicy::Disabled, false, false};
	// 初值可能等于默认值，此时 param_set 不发布通知；显式建立可消费的基线通知。
	param_notify_changes();
	EXPECT_TRUE(test_module.processParameterUpdate());
	EXPECT_FALSE(test_module.processParameterUpdate());
	EXPECT_EQ(mixing_output.minValue(1), minimum);
	EXPECT_EQ(mixing_output.maxValue(1), maximum);

	// 刻意不调用 setAllMinValues/MaxValues，保持与 PX4IO 相同的参数句柄更新路径。
	for (int32_t next_minimum : {1300, 1200, 1201}) {
		const uint32_t before = mixing_output.parameterUpdateCount();
		EXPECT_EQ(param_set(min_handle, &next_minimum), 0);
		EXPECT_EQ(mixing_output.minValue(1), minimum); // 通知未处理前缓存仍为旧值。
		EXPECT_TRUE(test_module.processParameterUpdate());
		EXPECT_EQ(mixing_output.parameterUpdateCount(), before + 1);
		EXPECT_EQ(mixing_output.minValue(1), next_minimum);
		EXPECT_EQ(mixing_output.output_limit_calc_single(1, -1.f), next_minimum);
		EXPECT_EQ(mixing_output.output_limit_calc_single(1, 1.f), maximum);
		EXPECT_EQ(mixing_output.minParamHandle(1), min_handle);
		minimum = next_minimum;
	}

	maximum = 1800;
	EXPECT_EQ(param_set(max_handle, &maximum), 0);
	EXPECT_TRUE(test_module.processParameterUpdate());
	EXPECT_EQ(mixing_output.maxValue(1), maximum);
	EXPECT_EQ(mixing_output.output_limit_calc_single(1, 1.f), maximum);
	EXPECT_EQ(mixing_output.maxParamHandle(1), max_handle);
	EXPECT_FALSE(test_module.processParameterUpdate());

	// 恢复全局参数，防止本用例改变其他混控测试的初始条件。
	EXPECT_EQ(param_set(min_handle, &saved_min), 0);
	EXPECT_EQ(param_set(max_handle, &saved_max), 0);
	EXPECT_EQ(param_set(reverse_handle, &saved_reverse), 0);
}

TEST_F(MixerModuleTest, OutputLimitCalcSingle)
{
	OutputModuleTest test_module;
	test_module.configureFunctions({(int)OutputFunction::Motor1});
	TestMixingOutput mixing_output{PARAM_PREFIX, MAX_NUM_OUTPUTS, test_module, MixingOutput::SchedulingPolicy::Disabled, false, false};

	mixing_output.setAllMinValues(MIN_VALUE); // default range [1000,2000]
	mixing_output.setAllMaxValues(MAX_VALUE);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.f), 1000); // In range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -.5f), 1250);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.f), 1500);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, .5f), 1750);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.f), 2000);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.1f), 1000); // Out of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.1f), 2000);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1000.f), 1000); // Way ouf of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1000.f), 2000);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.0005), 1500); // Rounding down
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.0015), 1501); // Rounding up
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.002), 1501); // Exact value

	mixing_output.setAllMinValues(0); // lower range [0,20]
	mixing_output.setAllMaxValues(20);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.f), 0); // In range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -.5f), 5);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.f), 10);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, .5f), 15);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.f), 20);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.1f), 0); // Out of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.1f), 20);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1000.f), 0); // Way ouf of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1000.f), 20);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.025), 10); // Rounding down
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.075), 11); // Rounding up
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.1), 11); // Exact value

	mixing_output.setAllMinValues(20); // inverted range [20,0]
	mixing_output.setAllMaxValues(0);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.f), 20); // In range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -.5f), 15);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.f), 10);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, .5f), 5);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.f), 0);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1.1f), 20); // Out of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1.1f), 0);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, -1000.f), 20); // Way ouf of range
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 1000.f), 0);
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.025), 10); // Rounding down
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.075), 9); // Rounding up
	EXPECT_EQ(mixing_output.output_limit_calc_single(0, 0.1), 9); // Exact value
}
