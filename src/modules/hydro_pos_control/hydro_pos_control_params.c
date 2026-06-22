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
 * Velocity calculation method for debug_vect position.
 *
 * 0: sliding-window linear regression.
 * 1: IMU + position Kalman filter.
 *
 * @value 0 Sliding window
 * @value 1 Kalman
 * @min 0
 * @max 1
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_VEL_METHOD, 0);

/**
 * Sliding-window sample count for velocity calculation.
 *
 * @min 2
 * @max 100
 * @increment 1
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_VEL_WIN, 10);

/**
 * Kalman velocity filter acceleration noise.
 *
 * Larger values follow IMU acceleration faster; smaller values rely more on
 * position correction.
 *
 * @unit m/s^2
 * @min 0.001
 * @max 20.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_SIG_ACC, 1.5f);

/**
 * Kalman velocity filter accelerometer bias random walk.
 *
 * @unit m/s^2
 * @min 0.0001
 * @max 1.0
 * @decimal 4
 * @increment 0.005
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_SIG_BIAS, 0.02f);

/**
 * Kalman velocity filter lever-arm random walk.
 *
 * The lever arm is the vector from mocap rigid-body origin R to IMU origin I,
 * expressed in R frame. It is normally constant, so keep this value at 0 unless
 * you explicitly want the filter to slowly adapt the lever arm online.
 *
 * @unit m
 * @min 0.0
 * @max 0.1
 * @decimal 5
 * @increment 0.0001
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_SIG_LEV, 0.0f);

/**
 * Kalman velocity filter mocap/debug_vect position noise.
 *
 * @unit m
 * @min 0.0001
 * @max 1.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_SIG_POS, 0.002f);

/**
 * Kalman velocity filter initial velocity standard deviation.
 *
 * @unit m/s
 * @min 0.001
 * @max 10.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_INIT_V, 1.0f);

/**
 * Kalman velocity filter initial acceleration bias standard deviation.
 *
 * @unit m/s^2
 * @min 0.001
 * @max 10.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_INIT_B, 0.5f);

/**
 * Kalman velocity filter initial lever-arm standard deviation.
 *
 * Larger values allow the 12-state filter to correct uncertain R->I lever-arm
 * measurements when there is enough rotational excitation.
 *
 * @unit m
 * @min 0.0001
 * @max 1.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_INIT_L, 0.05f);

/**
 * Kalman velocity filter maximum IMU prediction step.
 *
 * Larger input intervals are split into smaller prediction steps.
 *
 * @unit s
 * @min 0.001
 * @max 0.1
 * @decimal 4
 * @increment 0.001
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_MAX_DT, 0.01f);

/**
 * Kalman velocity filter position innovation chi-square gate.
 *
 * For 3D position, 16.27 is approximately the 99.9% gate.
 *
 * @min 1.0
 * @max 100.0
 * @decimal 2
 * @increment 0.5
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_GATE, 16.27f);

/**
 * Kalman velocity filter gravity along debug_vect z axis.
 *
 * Use +9.80665 when debug_vect z is down/NED-like. Use -9.80665 when the
 * position world frame is z-up.
 *
 * @unit m/s^2
 * @min -15.0
 * @max 15.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_GRAV_Z, 9.80665f);

/**
 * Kalman filter lever arm x component.
 *
 * Vector from mocap rigid-body origin R to IMU origin I, expressed in R/body
 * frame. Positive x is body forward when R is aligned with body FRD.
 *
 * @unit m
 * @min -2.0
 * @max 2.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_LEV_X, 0.0f);

/**
 * Kalman filter lever arm y component.
 *
 * Vector from mocap rigid-body origin R to IMU origin I, expressed in R/body
 * frame. Positive y is body right when R is aligned with body FRD.
 *
 * @unit m
 * @min -2.0
 * @max 2.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_LEV_Y, 0.0f);

/**
 * Kalman filter lever arm z component.
 *
 * Vector from mocap rigid-body origin R to IMU origin I, expressed in R/body
 * frame. Positive z is body down when R is aligned with body FRD.
 *
 * @unit m
 * @min -2.0
 * @max 2.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_KF_LEV_Z, 0.0f);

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
PARAM_DEFINE_FLOAT(HY_MASS, 2.977f);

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
 * Manual stick to attitude setpoint limits
 * =====================
 */

/**
 * Maximum roll angle generated from the roll stick.
 *
 * @unit deg
 * @min 0.0
 * @max 90.0
 * @decimal 1
 * @increment 0.5
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_POS_R_MAX, 45.0f);

/**
 * Maximum pitch angle generated from the pitch stick.
 *
 * @unit deg
 * @min 0.0
 * @max 90.0
 * @decimal 1
 * @increment 0.5
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_POS_P_MAX, 30.0f);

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
