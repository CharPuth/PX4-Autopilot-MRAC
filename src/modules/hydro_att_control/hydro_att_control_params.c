/****************************************************************************
 *
 *   Copyright (c) 2013-2023 PX4 Development Team. All rights reserved.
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
 * AS IS AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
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
 * @file hydro_att_control_params.c
 *
 * Parameters defined by the fixed-wing attitude control task
 *
 * @author Lorenz Meier <lorenz@px4.io>
 * @author Thomas Gubler <thomas@px4.io>
 */

/**
 * Attitude Roll Time Constant
 *
 * This defines the latency between a roll step input and the achieved setpoint
 * (inverse to a P gain). Smaller systems may require smaller values.
 *
 * @unit s
 * @min 0.2
 * @max 1.0
 * @decimal 2
 * @increment 0.05
 * @group Hydro Attitude Control
 */
PARAM_DEFINE_FLOAT(HY_R_TC, 0.4f);

/**
 * Attitude pitch time constant
 *
 * This defines the latency between a pitch step input and the achieved setpoint
 * (inverse to a P gain). Smaller systems may require smaller values.
 *
 * @unit s
 * @min 0.2
 * @max 1.0
 * @decimal 2
 * @increment 0.05
 * @group Hydro Attitude Control
 */
PARAM_DEFINE_FLOAT(HY_P_TC, 0.2f);

/**
 * Maximum positive / up pitch rate setpoint
 *
 * @unit rad/s
 * @min 0.0
 * @max 3.142
 * @decimal 3
 * @increment 0.01
 * @group Hydro Attitude Control
 */
PARAM_DEFINE_FLOAT(HY_P_RMAX_POS, 1.2f);

/**
 * Maximum negative / down pitch rate setpoint
 *
 * @unit rad/s
 * @min 0.0
 * @max 3.142
 * @decimal 3
 * @increment 0.01
 * @group Hydro Attitude Control
 */
PARAM_DEFINE_FLOAT(HY_P_RMAX_NEG, 1.2f);

/**
 * Maximum roll rate setpoint
 *
 * @unit rad/s
 * @min 0.0
 * @max 3.142
 * @decimal 3
 * @increment 0.01
 * @group Hydro Attitude Control
 */
PARAM_DEFINE_FLOAT(HY_R_RMAX, 1.2f);

/**
 * Maximum yaw rate setpoint
 *
 * @unit rad/s
 * @min 0.0
 * @max 3.142
 * @decimal 3
 * @increment 0.01
 * @group Hydro Attitude Control
 */
PARAM_DEFINE_FLOAT(HY_Y_RMAX, 1.2f);

/**
 * Maximum manually added yaw rate
 *
 * This is the maximum yaw rate setpoint generated from the yaw stick in
 * attitude-controlled hydro flight modes.
 *
 * @unit rad/s
 * @min 0.0
 * @decimal 3
 * @increment 0.01
 * @group Hydro Attitude Control
 */
PARAM_DEFINE_FLOAT(HY_MAN_YR_MAX, 1.2f);

/**
 * Maximum speed used by coordinated-turn yaw
 *
 * Upper bound applied to the measured or fallback speed used in the
 * coordinated-turn yaw-rate formula.
 *
 * @unit m/s
 * @min 0.5
 * @decimal 1
 * @increment 0.5
 * @group Hydro Attitude Control
 */
PARAM_DEFINE_FLOAT(HY_AIRSPD_MAX, 5.0f);

/**
 * Minimum valid speed for coordinated-turn yaw
 *
 * Coordinated-turn yaw is disabled when measured speed is at or below this
 * threshold. Above the threshold it is also used as the lower bound of the
 * speed denominator. It must match the minimum speed at which the model is valid.
 *
 * @unit m/s
 * @min 0.5
 * @decimal 1
 * @increment 0.5
 * @group Hydro Attitude Control
 */
PARAM_DEFINE_FLOAT(HY_AIRSPD_STALL, 1.0f);

