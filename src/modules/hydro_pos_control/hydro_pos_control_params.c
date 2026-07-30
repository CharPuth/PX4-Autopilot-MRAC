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
 * @group Hydro Roll Control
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
 * @group Hydro Pitch Control
 */
PARAM_DEFINE_FLOAT(HY_POS_P_MAX, 30.0f);

/**
 * Tail pitch attitude setpoint.
 *
 * Absolute pitch attitude target used when HY_P_SRC is set to 1.
 * This parameter only replaces the manual-stick pitch target in stabilized
 * manual flight; AUTO and OFFBOARD keep their original setpoint sources.
 *
 * @unit deg
 * @min -90.0
 * @max 90.0
 * @decimal 1
 * @increment 0.5
 * @group Hydro Pitch Control
 */
PARAM_DEFINE_FLOAT(HY_P_SP, 0.0f);

/**
 * Tail pitch setpoint source in stabilized manual flight.
 *
 * Selects whether the tail pitch attitude target is generated from the
 * manual pitch stick or read directly from HY_P_SP.
 *
 * @value 0 Manual pitch stick
 * @value 1 QGC parameter HY_P_SP
 * @group Hydro Pitch Control
 */
PARAM_DEFINE_INT32(HY_P_SRC, 0);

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
 * @group Hydro Velocity Sliding
 */
PARAM_DEFINE_FLOAT(HY_POS_JMP_GATE, 0.15f);

/**
 * Sliding-window sample count for velocity calculation.
 *
 * @min 2
 * @max 100
 * @increment 1
 * @group Hydro Velocity Sliding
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
 * @group Hydro Velocity Control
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
 * @group Hydro Velocity Control
 */
PARAM_DEFINE_FLOAT(HY_KF_SIG_BIAS, 0.02f);

/**
 * Kalman velocity filter lever-arm random walk.
 *
 * The lever arm is the vector from mocap rigid-body origin R to IMU origin I,
 * expressed in Body FRD. It is normally constant, so keep this value at 0
 * unless you explicitly want the filter to slowly adapt the lever arm online.
 *
 * @unit m
 * @min 0.0
 * @max 0.1
 * @decimal 5
 * @increment 0.0001
 * @group Hydro Velocity Control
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
 * @group Hydro Velocity Control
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
 * @group Hydro Velocity Control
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
 * @group Hydro Velocity Control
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
 * @group Hydro Velocity Control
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
 * @group Hydro Velocity Control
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
 * @group Hydro Velocity Control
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
 * @group Hydro Velocity Control
 */
PARAM_DEFINE_FLOAT(HY_KF_GRAV_Z, 9.80665f);

/**
 * Kalman filter lever arm x component.
 *
 * Vector from mocap rigid-body origin R to IMU origin I, expressed in Body
 * FRD. Positive x is body forward. The default -0.05 m follows the measured
 * robot geometry in Doc/坐标系对齐.pdf: the IMU is about 5 cm behind the rigid
 * origin after SENS_BOARD_ROT=Yaw 180 deg is applied.
 *
 * @unit m
 * @min -2.0
 * @max 2.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Velocity Control
 */
PARAM_DEFINE_FLOAT(HY_KF_LEV_X, -0.05f);

/**
 * Kalman filter lever arm y component.
 *
 * Vector from mocap rigid-body origin R to IMU origin I, expressed in Body
 * FRD. Positive y is body right.
 *
 * @unit m
 * @min -2.0
 * @max 2.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Velocity Control
 */
PARAM_DEFINE_FLOAT(HY_KF_LEV_Y, 0.0f);

/**
 * Kalman filter lever arm z component.
 *
 * Vector from mocap rigid-body origin R to IMU origin I, expressed in Body
 * FRD. Positive z is body down. The default +0.30 m follows the measured
 * vertical separation in Doc/坐标系对齐.pdf.
 *
 * @unit m
 * @min -2.0
 * @max 2.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Velocity Control
 */
PARAM_DEFINE_FLOAT(HY_KF_LEV_Z, 0.30f);

/**
 * Enable hydro thrust scaling by battery voltage.
 *
 * When enabled, hydro_pos_control multiplies the final Fx/Fz setpoints by the
 * valid compensation factor supplied in battery_status.scale.
 *
 * @boolean
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_BAT_SCALE_EN, 0);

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
 * Hydro speed setpoint
 *
 * The non-negative resultant speed setpoint used by the hydro speed controller.
 *
 * @unit m/s
 * @min 0.0
 * @decimal 2
 * @increment 0.01
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_SPEED_SP, 0.f);

/**
 * Alternative speed used when velocity measurement is unavailable.
 *
 * hydro_pos_control publishes the square of this non-negative speed through
 * hydro_velocity.speed_squared when the selected estimator has no valid output
 * or the mocap input times out.
 *
 * @unit m/s
 * @min 0.0
 * @max 15.0
 * @decimal 2
 * @increment 0.01
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_ALT_SPEED, 1.0f);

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
 * STAB force controller method.
 *
 * Selects the depth and speed force controllers used by hydro_pos_control in
 * STAB mode. Other navigation modes keep their existing behavior.
 *
 * @value 0 PID
 * @value 1 MRAC
 * @min 0
 * @max 1
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_CTRL_METHOD, 0);

/**
 * Longitudinal speed PID proportional gain.
 *
 * The speed error is the commanded resultant speed minus the measured
 * resultant speed. This gain converts that error to body-x force.
 * The default is a fixed initial tuning value that preserves the former
 * nominal response; it is not recalculated from any MRAC parameter at runtime.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_V_PID_P, 5.954f);

/**
 * Longitudinal speed PID integral gain.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_V_PID_I, 0.0f);

/**
 * Longitudinal speed PID derivative gain.
 *
 * The derivative is taken from the measured speed to avoid setpoint kick.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_V_PID_D, 0.0f);

/**
 * Longitudinal speed force feed-forward gain.
 *
 * This gain multiplies the commanded resultant speed and adds the result to
 * the speed PID force output.
 *
 * @min -1000.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_V_PID_FF, 0.0f);

/**
 * Longitudinal speed PID integral-output limit.
 *
 * This limits the I term itself, in newtons. Zero disables the separate I-term
 * limit; the final output remains limited by HY_MIN_THRUST/HY_MAX_THRUST.
 *
 * @unit N
 * @min 0.0
 * @max 500.0
 * @decimal 2
 * @increment 0.1
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_V_PID_IMAX, 5.0f);

/**
 * Longitudinal speed PID error deadband.
 *
 * @unit m/s
 * @min 0.0
 * @max 10.0
 * @decimal 3
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_V_PID_DB, 0.01f);

/**
 * Depth-position outer-loop PID proportional gain.
 *
 * The outer loop converts depth error to a downward-positive vertical-speed
 * setpoint for the depth-velocity inner loop.
 * Together with the default inner-loop P gain, the default approximates the
 * former direct depth PD response before vertical-speed saturation. Both gains
 * are now independent QGC parameters.
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_P, 1.111f);

/**
 * Depth-position outer-loop PID integral gain.
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_I, 0.0f);

/**
 * Depth-position outer-loop PID derivative gain.
 *
 * The derivative is taken from measured depth and therefore supplies damping
 * without a derivative kick when HY_DEPTH_SP changes.
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_D, 0.0f);

/**
 * Depth-position outer-loop integral-output limit.
 *
 * This limits the outer-loop I term in m/s. Zero disables its separate limit;
 * the complete outer-loop output remains limited by +/-HY_DP_VEL_MAX.
 *
 * @unit m/s
 * @min 0.0
 * @max 10.0
 * @decimal 3
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_IMAX, 1.0f);

/**
 * Depth-position outer-loop error deadband.
 *
 * @unit m
 * @min 0.0
 * @max 10.0
 * @decimal 3
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_DB, 0.01f);

/**
 * Absolute vertical-speed setpoint limit from the depth-position outer loop.
 *
 * The outer-loop output is limited symmetrically to +/- this value. Depth and
 * vertical speed are positive downward.
 *
 * @unit m/s
 * @min 0.0
 * @max 10.0
 * @decimal 2
 * @increment 0.1
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_VEL_LIM, 1.0f);

/**
 * Depth-velocity inner-loop PID proportional gain.
 *
 * The inner loop converts downward-positive vertical-speed error to body-z
 * force in newtons.
 * Together with the default outer-loop P gain, the default approximates the
 * former direct depth PD response before vertical-speed saturation. Both gains
 * are now independent QGC parameters.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_P, 10.717f);

/**
 * Depth-velocity inner-loop PID integral gain.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_I, 0.0f);

/**
 * Depth-velocity inner-loop PID derivative gain.
 *
 * The derivative is taken from measured vertical speed to avoid setpoint kick.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_D, 0.0f);

/**
 * Depth-velocity force feed-forward gain.
 *
 * This gain multiplies the vertical-speed setpoint and adds the result to the
 * inner-loop force output before the HY_G_BAR trim is applied.
 *
 * @min -1000.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_FF, 0.0f);

/**
 * Depth-velocity inner-loop integral-output limit.
 *
 * This limits the I term itself in newtons. Zero disables the separate I-term
 * limit; final Fz remains limited by HY_FZ_MIN/HY_FZ_MAX.
 *
 * @unit N
 * @min 0.0
 * @max 500.0
 * @decimal 2
 * @increment 0.1
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_IMAX, 50.0f);

/**
 * Depth-velocity inner-loop error deadband.
 *
 * @unit m/s
 * @min 0.0
 * @max 10.0
 * @decimal 3
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_DB, 0.01f);

/**
 * Debug array publication type.
 *
 * Selects which debug_array payload hydro_pos_control publishes.
 *
 * 0: velocity estimator comparison.
 * 1: control state and force outputs.
 * 2: allocation residual input and treated residual.
 *
 * @value 0 Velocity
 * @value 1 Control
 * @value 2 Residual
 * @min 0
 * @max 2
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_DBG_TYPE, 0);

/**
 * =====================
 * MRAC (Depth/Speed) model parameters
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
 * Net gravity / trim force used by the depth PID and DepthMRAC.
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
 * Depth reference-model natural frequency used by MRAC.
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
 * Depth reference-model damping ratio used by MRAC.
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
 * Depth MRAC control-effectiveness learning rate.
 *
 * Gamma gain for the Fz command regressor used to adapt Lambda.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G0, 0.0f);

/**
 * Depth MRAC linear vertical-speed learning rate.
 *
 * Gamma gain for the vertical-speed regressor w.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G1, 0.0f);

/**
 * Depth MRAC quadratic vertical-speed learning rate.
 *
 * Gamma gain for the quadratic vertical-speed regressor w*abs(w).
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G2, 0.0f);

/**
 * Depth MRAC quadratic forward-speed learning rate.
 *
 * Gamma gain for the quadratic forward-speed regressor u*abs(u).
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G3, 0.0f);

/**
 * Depth MRAC pitch-coupling learning rate.
 *
 * Gamma gain for the forward-speed and pitch-rate regressor u*q.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G4, 0.0f);

/**
 * Depth MRAC constant-disturbance learning rate.
 *
 * Gamma gain for the constant regressor used to adapt steady disturbances.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G5, 0.0f);

/**
 * Speed reference-model pole used by MRAC (lambda).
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
 * Speed MRAC control-effectiveness learning rate.
 *
 * Gamma gain for the Fx command regressor used to adapt Lambda.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G0, 0.0f);

/**
 * Speed MRAC linear forward-speed learning rate.
 *
 * Gamma gain for the forward-speed regressor u.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G1, 0.0f);

/**
 * Speed MRAC quadratic forward-speed learning rate.
 *
 * Gamma gain for the quadratic forward-speed regressor u*abs(u).
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G2, 0.0f);

/**
 * Speed MRAC quadratic vertical-speed learning rate.
 *
 * Gamma gain for the quadratic vertical-speed regressor w*abs(w).
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G3, 0.0f);

/**
 * Speed MRAC pitch-coupling learning rate.
 *
 * Gamma gain for the vertical-speed and pitch-rate regressor w*q.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G4, 0.0f);

/**
 * Speed MRAC constant-disturbance learning rate.
 *
 * Gamma gain for the constant regressor used to adapt steady disturbances.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G5, 0.0f);

/**
 * Disable residual compensation
 *
 * Selects whether the residual compensation is disabled.
 *
 * @value 0 enabled
 * @value 1 disabled
 * @min 0
 * @max 1
 * @group Hydro MRAC
 */
PARAM_DEFINE_INT32(HY_RES_DISABLE, 0);

/**
 * Output force limits used by PID and MRAC (provided by the top-level module).
 *
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_FZ_MIN, -50.0f);
PARAM_DEFINE_FLOAT(HY_FZ_MAX, 50.0f);

/**
 * Minimum longitudinal thrust command.
 *
 * This lower limit is applied to the Fx command generated by the hydro speed
 * controller. The default preserves the former symmetric +/-26 N limit.
 *
 * @unit N
 * @min -500.0
 * @max 0.0
 * @decimal 1
 * @increment 0.1
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_MIN_THRUST, -5.0f);

/**
 * Maximum thrust of a single underwater thruster.
 *
 * This physical limit is used by hydro_pos_control to cap Fx commands and by
 * hydro_allocator to normalize individual thruster outputs.
 *
 * @unit N
 * @min 0.0
 * @decimal 1
 * @increment 0.1
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_MAX_THRUST, 30.0f);

/**
 * Manual throttle-to-Fx output limit.
 *
 * Limits the normalized Fx setpoint generated from the throttle stick when
 * hydro_pos_control falls back to manual thrust because mocap is unavailable.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_MAN_FX_THR, 0.5f);

/**
 * Manual pitch-to-Fz output limit.
 *
 * Limits the normalized Fz setpoint generated from the pitch stick when
 * hydro_pos_control falls back to manual thrust because mocap is unavailable.
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @decimal 2
 * @increment 0.01
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_MAN_FZ_THR, 0.5f);
