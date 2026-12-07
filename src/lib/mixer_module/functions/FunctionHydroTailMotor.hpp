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

#pragma once

#include "FunctionProviderBase.hpp"

#include <math.h>

/** 功能：预留独立的 tail_motor 输出功能，不占用 Motor1~12 或 Servo1~8。
 * 输入输出参数：尚未接入控制源；正常路径始终返回 NAN，由 MixingOutput 使用 DIS 停机值。
 * 用法：SP5PWM_FUNC1=452 映射至 PF7；仅显式 Actuator Testing 可以临时覆盖停机值。
 */
class FunctionHydroTailMotor : public FunctionProviderBase
{
public:
	/** 功能：创建尾翼电机输出接口。
	 * 输入输出参数：context 为框架上下文，此占位接口不使用；返回新对象。
	 * 用法：由 MixingOutput 的输出函数注册表调用。
	 */
	static FunctionProviderBase *allocate(const Context &context)
	{
		(void)context;
		return new FunctionHydroTailMotor();
	}

	/** 功能：保留框架更新入口，当前不订阅任何控制量。
	 * 输入输出参数：无。
	 * 用法：每次混控更新调用；后续接入控制源时应在此实现数据更新及超时检查。
	 */
	void update() override {}

	/** 功能：正常运行始终请求停机，包括已经解锁的状态。
	 * 输入输出参数：func 为 Hydro_Tail_Motor；返回 NAN，表示使用配置的 DIS 脉宽。
	 * 用法：MixingOutput 读取输出时调用；不能返回 0，因混控的 0 对应脉宽中点。
	 */
	float value(OutputFunction func) override
	{
		(void)func;
		return NAN;
	}

	/** 功能：禁止将单向电机按舵机策略在预解锁阶段驱动。
	 * 输入输出参数：无输入；返回 false。
	 * 用法：MixingOutput 的 prearm 门控调用，后续接入控制源时仍须保留。
	 */
	bool allowPrearmControl() const override { return false; }

	/** 功能：默认故障保护采用 DIS 停机值，而非 MIN/MAX 的中点。
	 * 输入输出参数：func 为 Hydro_Tail_Motor；返回 NAN。
	 * 用法：FAIL=-1 时由 MixingOutput 调用；显式 FAIL 参数仍遵循标准框架。
	 */
	float defaultFailsafeValue(OutputFunction func) const override
	{
		(void)func;
		return NAN;
	}
};
