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
 * @file hydro_pos_control_params.c
 *
 * Parameters defined by the hydro position control task
 *
 */

/**
 * Hydro depth setpoint
 *
 * The depth setpoint for an altitude controlled mode.
 *
 * @unit m
 * @min -3.0
 * @max 3.0
 * @decimal 2
 * @increment 0.01
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_DEPTH_SP, 0.f);

/**
 * Position jump rejection gate for debug_vect velocity derivative.
 *
 * The derivative estimator rejects a new position sample if its residual to the
 * current sliding-window trend is larger than this value, unless the adaptive
 * residual-based gate is larger.
 *
 * @unit m
 * @min 0.01
 * @max 5.0
 * @decimal 3
 * @increment 0.01
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_POS_JMP_GATE, 0.15f);

/**
 * =====================
 * MRAC (Depth/Speed) parameters
 * =====================
 */

/**
 * Vehicle equivalent mass used by MRAC.
 *
 * @unit kg
 * @min 0.1
 * @max 200.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_MASS, 10.0f);

/**
 * Net gravity / trim force used in DepthMRAC initialization.
 *
 * @unit N
 * @min -500.0
 * @max 500.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_G_BAR, 0.0f);

/**
 * Max thrust magnitude used for speed channel limit design.
 *
 * @unit N
 * @min 0.0
 * @max 500.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_T_MAX, 50.0f);

/**
 * Depth MRAC reference model natural frequency.
 *
 * @unit rad/s
 * @min 0.1
 * @max 50.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_OMEGA, 2.0f);

/**
 * Depth MRAC reference model damping ratio.
 *
 * @unit
 * @min 0.1
 * @max 2.0
 * @decimal 3
 * @increment 0.05
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_ZETA, 0.9f);

/**
 * Depth MRAC Lambda lower bound.
 *
 * @unit
 * @min 0.01
 * @max 10.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_LMIN, 0.2f);

/**
 * Depth MRAC Theta norm upper bound.
 *
 * @unit
 * @min 0.0
 * @max 1000.0
 * @decimal 3
 * @increment 1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_TMAX, 50.0f);

/**
 * Depth MRAC Gamma diagonal (6 elements).
 *
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G0, 0.0f);
PARAM_DEFINE_FLOAT(HY_D_G1, 0.0f);
PARAM_DEFINE_FLOAT(HY_D_G2, 0.0f);
PARAM_DEFINE_FLOAT(HY_D_G3, 0.0f);
PARAM_DEFINE_FLOAT(HY_D_G4, 0.0f);
PARAM_DEFINE_FLOAT(HY_D_G5, 0.0f);

/**
 * Speed MRAC reference model pole (lambda).
 *
 * @unit 1/s
 * @min 0.1
 * @max 50.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_LAMBDA, 2.0f);

/**
 * Speed MRAC Lambda lower bound.
 *
 * @unit
 * @min 0.01
 * @max 10.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_LMIN, 0.2f);

/**
 * Speed MRAC Theta norm upper bound.
 *
 * @unit
 * @min 0.0
 * @max 1000.0
 * @decimal 3
 * @increment 1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_TMAX, 50.0f);

/**
 * Speed MRAC Gamma diagonal (6 elements).
 *
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G0, 0.0f);
PARAM_DEFINE_FLOAT(HY_V_G1, 0.0f);
PARAM_DEFINE_FLOAT(HY_V_G2, 0.0f);
PARAM_DEFINE_FLOAT(HY_V_G3, 0.0f);
PARAM_DEFINE_FLOAT(HY_V_G4, 0.0f);
PARAM_DEFINE_FLOAT(HY_V_G5, 0.0f);

/**
 * Output force limits used by MRAC (provided to library from top module).
 *
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_FZ_MIN, -50.0f);
PARAM_DEFINE_FLOAT(HY_FZ_MAX, 50.0f);
PARAM_DEFINE_FLOAT(HY_FX_MIN, -50.0f);
PARAM_DEFINE_FLOAT(HY_FX_MAX, 50.0f);

/**
 * =====================
 * Mode parameters (MANUAL/STAB)
 * =====================
 */

/**
 * STAB yaw rate limit.
 *
 * @unit deg/s
 * @min 0.0
 * @max 360.0
 * @decimal 1
 * @increment 1
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_YAW_R_MAX, 45.0f);

/**
 * =====================
 * MANUAL mode output limits (non-normalized)
 * =====================
 */

/**
 * Manual Fx minimum.
 *
 * @unit N
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_FX_MAN_MIN, -50.0f);

/**
 * Manual Fx maximum.
 *
 * @unit N
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_FX_MAN_MAX, 50.0f);

/**
 * Manual Fz minimum.
 *
 * @unit N
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_FZ_MAN_MIN, -50.0f);

/**
 * Manual Fz maximum.
 *
 * @unit N
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_FZ_MAN_MAX, 50.0f);

/**
 * Manual Tx minimum.
 *
 * @unit Nm
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_TX_MAN_MIN, -10.0f);

/**
 * Manual Tx maximum.
 *
 * @unit Nm
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_TX_MAN_MAX, 10.0f);

/**
 * Manual Ty minimum.
 *
 * @unit Nm
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_TY_MAN_MIN, -10.0f);

/**
 * Manual Ty maximum.
 *
 * @unit Nm
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_TY_MAN_MAX, 10.0f);

/**
 * Manual Tz minimum.
 *
 * @unit Nm
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_TZ_MAN_MIN, -10.0f);

/**
 * Manual Tz maximum.
 *
 * @unit Nm
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_TZ_MAN_MAX, 10.0f);
