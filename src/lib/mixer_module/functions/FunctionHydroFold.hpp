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
 ****************************************************************************/

#pragma once

#include "FunctionProviderBase.hpp"

#include <drivers/drv_hrt.h>
#include <uORB/topics/hydro_fold_setpoint.h>

/** 功能：将独立折叠指令接入 PX4 输出函数，同时在指令失效时停止 PWM。
 * 输入输出参数：context 提供工作队列；value() 返回归一化舵机位置或 NAN。
 * 用法：将 SP5PWM_FUNC2/3 分别映射为 Hydro_Wing_Fold/Hydro_Hydrofoil_Fold。
 */
class FunctionHydroFold : public FunctionProviderBase
{
public:
	/** 功能：创建折叠输出订阅。输入输出参数：context 为工作队列；无返回值。用法：由 MixingOutput 创建。 */
	explicit FunctionHydroFold(const Context &context) :
		_topic(&context.work_item, ORB_ID(hydro_fold_setpoint)) {}

	/** 功能：分配本输出函数。输入输出参数：context 为工作队列；返回新对象。用法：混控函数注册表调用。 */
	static FunctionProviderBase *allocate(const Context &context) { return new FunctionHydroFold(context); }

	/** 功能：缓存最新折叠指令。输入输出参数：无。用法：MixingOutput 周期更新时调用。 */
	void update() override { _topic.update(&_data); }

	/** 功能：提取指定折叠舵机指令，失效或超时返回 NAN 以停止输出。
	 * 输入输出参数：func 为机翼或水翼输出函数；返回 [-1,1] 或 NAN。
	 * 用法：混控在解锁/测试/故障保护判定时读取。
	 */
	float value(OutputFunction func) override
	{
		// HydroAllocator 每 100 ms 发布；300 ms 后视为控制链路中断。
		if (!_data.active || _data.timestamp == 0 || hrt_elapsed_time(&_data.timestamp) > 300000) {
			return NAN;
		}

		return func == OutputFunction::Hydro_Wing_Fold ? _data.wing_fold : _data.hydrofoil_fold;
	}

	/** 功能：返回订阅回调以降低输出延迟。输入输出参数：无；返回订阅指针。用法：混控初始化订阅时调用。 */
	uORB::SubscriptionCallbackWorkItem *subscriptionCallback() override { return &_topic; }

private:
	uORB::SubscriptionCallbackWorkItem _topic; // 接收 HydroAllocator 独立于 Servo1~8 的折叠指令。
	hydro_fold_setpoint_s _data{}; // 最近一次有效数据；timestamp 用于失联超时保护。
};
