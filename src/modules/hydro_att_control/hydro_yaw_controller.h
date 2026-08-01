/****************************************************************************
 *
 *   Copyright (c) 2020-2022 PX4 Development Team. All rights reserved.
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

/**
 * @file hydro_yaw_controller.h
 * Definition of a simple coordinated turn controller.
 *
 * Acknowledgements:
 *
 *   The control design is based on a design
 *   by Paul Riseborough and Andrew Tridgell, 2013,
 *   which in turn is based on initial work of
 *   Jonathan Challinger, 2012.
 */

#ifndef HYDRO_YAW_CONTROLLER_H
#define HYDRO_YAW_CONTROLLER_H

class YawController
{
public:
	YawController() = default;
	~YawController() = default;

	/**
	 * @brief 功能：根据当前姿态、pitch 欧拉角速度和有效航速计算协调转弯 yaw 目标。
	 *
	 * @usage HydroAttitudeControl 先计算本周期 pitch 欧拉角速度，再调用本函数得到 yaw 欧拉角速度和机体系角速度。
	 * @param roll_setpoint roll 目标角，单位 rad；传入 0 可关闭协调转弯欧拉 yaw 项。
	 * @param euler_pitch_rate_setpoint pitch 欧拉角速度目标，单位 rad/s。
	 * @param roll 当前估计 roll，单位 rad。
	 * @param pitch 当前估计 pitch，单位 rad。
	 * @param airspeed 已确认有效且大于 0 的速度，单位 m/s。
	 * @return yaw 机体系角速度目标，单位 rad/s；输入无效或倒置姿态时安全返回 0。
	 */
	float control_yaw(float roll_setpoint, float euler_pitch_rate_setpoint, float roll, float pitch,
			  float airspeed);

	void set_max_rate(float max_rate) { _max_rate = max_rate; }

	float get_euler_rate_setpoint() { return _euler_rate_setpoint; }
	float get_body_rate_setpoint() { return _body_rate_setpoint; }

private:
	float _max_rate{0.f}; ///< yaw 机体系目标角速度绝对限值，单位 rad/s。
	float _euler_rate_setpoint{0.f}; ///< 最近一次计算的协调转弯 yaw 欧拉角速度目标，单位 rad/s。
	float _body_rate_setpoint{0.f}; ///< 最近一次计算的 yaw 机体系角速度目标，单位 rad/s。
};

#endif // HYDRO_YAW_CONTROLLER_H
