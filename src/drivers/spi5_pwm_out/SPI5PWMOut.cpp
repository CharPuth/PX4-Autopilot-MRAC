/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

#include <arch/board/board.h>
#include <nuttx/arch.h>
#include <stm32_rcc.h>
#include <stm32_tim.h>

#include <board_config.h>
#include <px4_arch/micro_hal.h>
#include <px4_platform_common/module.h>
#include <lib/mixer_module/mixer_module.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/parameter_update.h>

using namespace time_literals;

namespace
{

constexpr uint32_t TimerTickHz = 4'000'000; // 0.25 us per count; each timer has its own CCR1.
constexpr uint32_t ServoRateHz = 330;
constexpr uint32_t PeriodCounts = (TimerTickHz + ServoRateHz / 2) / ServoRateHz;
constexpr uint16_t MaxPulseUs = 2500; // Safety clamp; QGC MIN/MAX can select a narrower span.

static_assert(STM32_APB2_TIM11_CLKIN % TimerTickHz == 0, "TIM11 cannot generate the requested tick");
static_assert(STM32_APB1_TIM13_CLKIN % TimerTickHz == 0, "TIM13 cannot generate the requested tick");
static_assert(STM32_APB1_TIM14_CLKIN % TimerTickHz == 0, "TIM14 cannot generate the requested tick");
static_assert(PeriodCounts <= 65536, "PWM period does not fit a 16-bit timer");

struct TimerChannel {
	uintptr_t base;       // Peripheral register base for one independently clocked timer.
	uint32_t clock_hz;    // Input timer clock, before the prescaler.
	uintptr_t clock_reg; // APB clock-enable register owned by this timer.
	uint32_t clock_bit;  // Bit enabling the peripheral clock.
	uint32_t pin_pwm;    // NuttX AF pin configuration for TIMx_CH1.
	uint32_t pin_low;    // Push-pull GPIO-low configuration for safe stop.
};

constexpr TimerChannel Channels[] {
	{
		STM32_TIM11_BASE, STM32_APB2_TIM11_CLKIN, STM32_RCC_APB2ENR, RCC_APB2ENR_TIM11EN,
		GPIO_SPI5_PWM_PF7, GPIO_SPI5_PWM_PF7_LOW
	},
	{
		STM32_TIM13_BASE, STM32_APB1_TIM13_CLKIN, STM32_RCC_APB1ENR, RCC_APB1ENR_TIM13EN,
		GPIO_SPI5_PWM_PF8, GPIO_SPI5_PWM_PF8_LOW
	},
	{
		STM32_TIM14_BASE, STM32_APB1_TIM14_CLKIN, STM32_RCC_APB1ENR, RCC_APB1ENR_TIM14EN,
		GPIO_SPI5_PWM_PF9, GPIO_SPI5_PWM_PF9_LOW
	},
};

/** 功能：把一只定时器配置为 330 Hz 的硬件 PWM Mode 1，初始比较值为零。
 * 输入输出参数：channel 为该路的寄存器、时钟和引脚描述；无返回值。
 * 用法：启动时逐路调用；先保持 GPIO 低电平，完成寄存器配置后才切换 AF。
 */
void init_timer(const TimerChannel &channel)
{
	px4_arch_configgpio(channel.pin_low);
	modifyreg32(channel.clock_reg, 0, channel.clock_bit);
	(void)getreg32(channel.clock_reg); // RCC write/read barrier before touching timer registers.

	putreg32(0, channel.base + STM32_GTIM_CR1_OFFSET);
	putreg32(0, channel.base + STM32_GTIM_DIER_OFFSET); // No update/compare IRQ or DMA request.
	putreg32(0, channel.base + STM32_GTIM_CCER_OFFSET);
	putreg32(channel.clock_hz / TimerTickHz - 1, channel.base + STM32_GTIM_PSC_OFFSET);
	putreg32(PeriodCounts - 1, channel.base + STM32_GTIM_ARR_OFFSET);
	putreg32(0, channel.base + STM32_GTIM_CCR1_OFFSET);
	putreg32((GTIM_CCMR_MODE_PWM1 << GTIM_CCMR1_OC1M_SHIFT) | GTIM_CCMR1_OC1PE,
		 channel.base + STM32_GTIM_CCMR1_OFFSET);
	putreg32(GTIM_CR1_ARPE, channel.base + STM32_GTIM_CR1_OFFSET);
	putreg32(GTIM_EGR_UG, channel.base + STM32_GTIM_EGR_OFFSET); // Latch PSC/ARR/CCR preloads.
	putreg32(GTIM_CCER_CC1E, channel.base + STM32_GTIM_CCER_OFFSET);
	px4_arch_configgpio(channel.pin_pwm);
	putreg32(GTIM_CR1_ARPE | GTIM_CR1_CEN, channel.base + STM32_GTIM_CR1_OFFSET);
}

/** 功能：关闭硬件输出并将引脚驱动为低电平。
 * 输入输出参数：channel 为待关闭通道；无返回值。
 * 用法：模块停止或初始化失败时逐路调用。
 */
void stop_timer(const TimerChannel &channel)
{
	putreg32(0, channel.base + STM32_GTIM_CCER_OFFSET);
	putreg32(0, channel.base + STM32_GTIM_CR1_OFFSET);
	px4_arch_configgpio(channel.pin_low);
}

} // namespace

class SPI5PWMOut final : public ModuleBase<SPI5PWMOut>, public OutputModuleInterface
{
public:
	/** 功能：建立三路独立 PWM 输出实例，可映射舵机或 PWM 电调。
	 * 输入输出参数：无；初始化混控接口和工作队列。
	 * 用法：由 task_spawn() 创建，硬件尚未启用。
	 */
	SPI5PWMOut() : OutputModuleInterface(MODULE_NAME, px4::wq_configurations::hp_default) {}

	/** 功能：停止定时器并恢复三个引脚为低电平。
	 * 输入输出参数：无。
	 * 用法：模块 stop、启动失败清理时自动调用。
	 */
	~SPI5PWMOut() override;

	/** 功能：启动硬件定时器和输出调度。
	 * 输入输出参数：无；成功返回 PX4_OK。
	 * 用法：只由 task_spawn() 调用一次。
	 */
	int init();

	/** 功能：创建本模块实例。
	 * 输入输出参数：argc、argv 为命令行参数；返回 PX4_OK 或错误码。
	 * 用法：执行 spi5_pwm_out start。
	 */
	static int task_spawn(int argc, char *argv[]);

	/** 功能：处理非标准命令。
	 * 输入输出参数：argc、argv 为命令行参数；返回命令处理结果。
	 * 用法：由 ModuleBase::main() 调用。
	 */
	static int custom_command(int argc, char *argv[]);

	/** 功能：打印模块用途和命令。
	 * 输入输出参数：reason 为可选错误原因；返回 PX4_OK。
	 * 用法：执行 spi5_pwm_out help 或输入无效命令时调用。
	 */
	static int print_usage(const char *reason = nullptr);

	/** 功能：打印三个通道的当前脉宽和定时器频率。
	 * 输入输出参数：无；返回 PX4_OK。
	 * 用法：执行 spi5_pwm_out status。
	 */
	int print_status() override;

	/** 功能：把 PX4 限幅和安全逻辑得到的脉宽写入独立的 CCR1。
	 * 输入输出参数：stop_motors 为电机停机标志；outputs 为脉宽数组；num_outputs 为通道数；
	 * num_control_groups_updated 为输入更新组数；成功返回 true。
	 * 用法：只由 MixingOutput::update() 调用；禁用通道写零，保持低电平。
	 */
	bool updateOutputs(bool stop_motors, uint16_t outputs[MAX_ACTUATORS], unsigned num_outputs,
			   unsigned num_control_groups_updated) override;

private:
	/** 功能：执行混控更新、参数刷新与订阅维护。
	 * 输入输出参数：无。
	 * 用法：PX4 工作队列调度；PWM 边沿由硬件独立产生，不进入本函数。
	 */
	void Run() override;

	MixingOutput _mixing_output{"SP5PWM", 3, *this, MixingOutput::SchedulingPolicy::Auto, false};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uint16_t _pulse_us[3] {}; // Last requested pulse widths, for status diagnostics only.
	bool _initialized{false}; // Prevent teardown writes before timer peripheral clocks are enabled.
};

/** 功能：执行实例析构并切断所有输出。
 * 输入输出参数：无。
 * 用法：模块正常 stop 或创建失败时自动执行。
 */
SPI5PWMOut::~SPI5PWMOut()
{
	if (_initialized) {
		for (const TimerChannel &channel : Channels) {
			stop_timer(channel);
		}
	}
}

/** 功能：初始化三只硬件定时器并安排第一次混控更新。
 * 输入输出参数：无；成功返回 PX4_OK。
 * 用法：仅在 SPI5 已从本构建移除时调用。
 */
int SPI5PWMOut::init()
{
	for (const TimerChannel &channel : Channels) {
		init_timer(channel);
	}

	_initialized = true;
	ScheduleNow();
	return PX4_OK;
}

/** 功能：把已计算的各路 PWM 脉宽写到各自的定时器。
 * 输入输出参数：见类内接口注释；成功返回 true。
 * 用法：在混控/解锁/故障保护判定之后调用，无软件边沿中断。
 */
bool SPI5PWMOut::updateOutputs(bool stop_motors, uint16_t outputs[MAX_ACTUATORS], unsigned num_outputs,
			       unsigned num_control_groups_updated)
{
	(void)stop_motors; // MixingOutput already applied per-function prearm, DIS/FAIL and lockdown policy.
	(void)num_control_groups_updated;

	for (unsigned i = 0; i < 3; ++i) {
		const uint16_t pulse_us = (i < num_outputs && _mixing_output.isFunctionSet(i))
					  ? (outputs[i] > MaxPulseUs ? MaxPulseUs : outputs[i]) : 0;
		_pulse_us[i] = pulse_us;
		putreg32(static_cast<uint32_t>(pulse_us) * (TimerTickHz / 1'000'000),
			 Channels[i].base + STM32_GTIM_CCR1_OFFSET);
	}

	return true;
}

/** 功能：定期维护控制订阅并响应参数变更。
 * 输入输出参数：无。
 * 用法：由工作队列运行；不影响硬件 PWM 的边沿时序。
 */
void SPI5PWMOut::Run()
{
	if (should_exit()) {
		ScheduleClear();
		_mixing_output.unregister();

		for (const TimerChannel &channel : Channels) {
			stop_timer(channel);
		}

		exit_and_cleanup();
		return;
	}

	_mixing_output.update();

	if (_parameter_update_sub.updated()) {
		parameter_update_s update{};
		_parameter_update_sub.copy(&update);
		updateParams();
	}

	_mixing_output.updateSubscriptions(true);
}

/** 功能：实例化模块并启动定时器。
 * 输入输出参数：argc、argv 是启动参数；返回 PX4_OK 或 PX4_ERROR。
 * 用法：由 ModuleBase 处理 start 命令时调用。
 */
int SPI5PWMOut::task_spawn(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
	SPI5PWMOut *instance = new SPI5PWMOut();

	if (instance == nullptr) {
		PX4_ERR("allocation failed");
		return PX4_ERROR;
	}

	_object.store(instance);
	_task_id = task_id_is_work_queue;

	if (instance->init() == PX4_OK) {
		return PX4_OK;
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;
	return PX4_ERROR;
}

/** 功能：报告不支持的自定义命令。
 * 输入输出参数：argc、argv 是命令行参数；返回 usage 结果。
 * 用法：由 ModuleBase 处理未知命令时调用。
 */
int SPI5PWMOut::custom_command(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
	return print_usage("unknown command");
}

/** 功能：展示输出状态以便调试和示波器校验。
 * 输入输出参数：无；返回 PX4_OK。
 * 用法：执行 spi5_pwm_out status。
 */
int SPI5PWMOut::print_status()
{
	_mixing_output.printStatus();
	PX4_INFO("PF7/TIM11 %u us, PF8/TIM13 %u us, PF9/TIM14 %u us at %.4f Hz",
		 unsigned(_pulse_us[0]), unsigned(_pulse_us[1]), unsigned(_pulse_us[2]),
		 double(TimerTickHz) / double(PeriodCounts));
	return PX4_OK;
}

/** 功能：显示驱动描述和标准 start/stop/status 命令。
 * 输入输出参数：reason 为可选提示；返回 PX4_OK。
 * 用法：执行 spi5_pwm_out help。
 */
int SPI5PWMOut::print_usage(const char *reason)
{
	if (reason != nullptr) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION("Three independent 330 Hz hardware PWM outputs for servos or PWM ESCs on SPI5 PF7/PF8/PF9.");
	PRINT_MODULE_USAGE_NAME("spi5_pwm_out", "driver");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return PX4_OK;
}

/** 功能：进入 PX4 模块命令分发器。
 * 输入输出参数：argc、argv 是 shell 参数；返回模块命令状态。
 * 用法：通过 nsh 调用 spi5_pwm_out。
 */
extern "C" __EXPORT int spi5_pwm_out_main(int argc, char *argv[])
{
	return SPI5PWMOut::main(argc, argv);
}
