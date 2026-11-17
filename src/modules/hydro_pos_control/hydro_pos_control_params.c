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
 * @group Hydro Attitude Setpoint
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
 * @group Hydro Attitude Setpoint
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
 * @group Hydro Attitude Setpoint
 */
PARAM_DEFINE_FLOAT(HY_P_SP, 3.0f);

/**
 * Tail pitch setpoint source in stabilized manual flight.
 *
 * Selects whether the tail pitch attitude target is generated from the
 * manual pitch stick or read directly from HY_P_SP.
 *
 * @value 0 Manual pitch stick
 * @value 1 QGC parameter HY_P_SP
 * @group Hydro Attitude Setpoint
 */
PARAM_DEFINE_INT32(HY_P_SRC, 1);

/**
 * Hydro position and velocity data source.
 *
 * Mocap preserves the existing DEBUG_VECT path and Motive-to-NED mapping. RTK
 * GPS consumes the UART driver's field-wise prioritized stream. Horizontal
 * position and speed require a differential-grade fix and define local
 * North=East=0 from the first valid sample. The Down coordinate is selected
 * independently by HY_GPS_DE_SRC and keeps its own sample timestamp.
 *
 * @value 0 Motion capture
 * @value 1 UART differential GPS
 * @min 0
 * @max 1
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_STATE_SRC, 0);

/**
 * Hydro depth data source when HY_STATE_SRC is UART differential GPS.
 *
 * The depth estimator uses depth_estimated and its sensor sample timestamp.
 * UART differential GPS uses altitude_msl_m and defines Down=0 from the first
 * valid GPS altitude after selecting the source. The two choices are admitted
 * and timed independently from the RTK horizontal state.
 * When the selected horizontal source (GPS or mocap) times out, selecting the
 * depth estimator also enables direct depth PID fallback with fresh depth data,
 * regardless of HY_STATE_SRC. Normal mocap control continues to use mocap depth.
 *
 * @value 0 depth estimator
 * @value 1 UART differential GPS
 * @min 0
 * @max 1
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_GPS_DE_SRC, 0);

/**
 * Position jump rejection gate for the selected state source velocity derivative.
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
 * Mocap rigid-origin to depth-reference lever arm x component.
 *
 * The vector is expressed in Body FRD. Hydro uses this value only in the NED
 * depth correction, whose analytic expression depends on roll/pitch but not yaw.
 *
 * @unit m
 * @min -2.0
 * @max 2.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Velocity Sliding
 */
PARAM_DEFINE_FLOAT(HY_MOC_LEV_X, -0.05f);

/**
 * Mocap rigid-origin to depth-reference lever arm y component.
 *
 * The vector is expressed in Body FRD and is only used for yaw-independent
 * NED depth compensation.
 *
 * @unit m
 * @min -2.0
 * @max 2.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Velocity Sliding
 */
PARAM_DEFINE_FLOAT(HY_MOC_LEV_Y, 0.0f);

/**
 * Mocap rigid-origin to depth-reference lever arm z component.
 *
 * Positive z is body down. The default +0.30 m follows the measured vertical
 * separation in Doc/坐标系对齐.pdf.
 *
 * @unit m
 * @min -2.0
 * @max 2.0
 * @decimal 4
 * @increment 0.001
 * @group Hydro Velocity Sliding
 */
PARAM_DEFINE_FLOAT(HY_MOC_LEV_Z, 0.30f);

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
 * Hydro depth setpoint increment
 *
 * Offset applied to HY_DEPTH_SP by manual_control_setpoint.aux5. The upper
 * switch position adds the increment, the lower position subtracts it, and
 * the middle position keeps the QGC setpoint. Invalid values are ignored.
 *
 * @unit m
 * @min 0.0
 * @max 0.06
 * @decimal 3
 * @increment 0.001
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_D_SP_INC, 0.05f);

/**
 * Hydro speed setpoint increment
 *
 * Offset applied to HY_SPEED_SP by manual_control_setpoint.aux6 when the QGC
 * speed source is selected. The upper switch position adds the increment, the
 * lower position subtracts it, and the middle position keeps the QGC setpoint.
 * Invalid values are ignored.
 *
 * @unit m/s
 * @min 0.0
 * @max 0.6
 * @decimal 2
 * @increment 0.01
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_V_SP_INC, 0.5f);

/**
 * Hydro speed setpoint source.
 *
 * Selects whether the horizontal speed target comes from HY_SPEED_SP or from
 * the RC throttle stick. The RC source has priority and bypasses the aux6
 * increment. When the RC source is selected, an invalid RC input produces a
 * zero speed target.
 *
 * @value 0 QGC parameter
 * @value 1 RC throttle
 * @min 0
 * @max 1
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_V_SP_SRC, 0);

/**
 * Maximum RC throttle speed setpoint.
 *
 * Sets the horizontal speed target at maximum throttle when HY_V_SP_SRC is set
 * to RC throttle. The throttle range [-1, 1] is mapped linearly to
 * [0, HY_V_SP_MAX].
 *
 * @unit m/s
 * @min 0.0
 * @max 15.0
 * @decimal 2
 * @increment 0.01
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_V_SP_MAX, 2.0f);

/**
 * Alternative speed used when velocity measurement is unavailable.
 *
 * hydro_pos_control publishes the square of this non-negative speed through
 * hydro_velocity.speed_squared when the sliding-window estimator has no valid output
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
 * STAB force controller method.
 *
 * Selects the depth and speed force controllers used by hydro_pos_control in
 * STAB mode. Other navigation modes keep their existing behavior.
 *
 * @value 0 PID
 * @value 1 MRAC
 * @value 2 Cascaded PID
 * @min 0
 * @max 2
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_CTRL_METHOD, 0);

/**
 * Enable MRAC adaptive compensation.
 *
 * This parameter is used only when HY_CTRL_METHOD is set to MRAC. When
 * disabled, both depth and speed controllers use only their limited baseline
 * controller output. Adaptive parameters are not used or updated. Changing
 * this setting resets the MRAC states before the next control update.
 *
 * @boolean
 * @group Hydro MRAC
 */
PARAM_DEFINE_INT32(HY_ADAPT_EN, 1);

/**
 * Debug array publication type.
 *
 * Selects which debug_array payload hydro_pos_control publishes.
 *
 * 0: sliding-window world velocity and yaw-independent speed.
 * 1: PID targets, measurements, output components and total force outputs.
 * 2: allocation residual input and treated residual.
 * 3: normalized motor and servo outputs.
 * 4: MRAC targets, measurements, reference states, outputs, residuals, adaptive parameters, Theta norms and theta_dot.
 *
 * @value 0 Velocity
 * @value 1 PID Control
 * @value 2 Residual
 * @value 3 Actuator
 * @value 4 MRAC Control
 * @min 0
 * @max 4
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_DBG_TYPE, 0);

/**
 * Debug array publication rate.
 *
 * Controls how often hydro_pos_control publishes the selected debug_array
 * payload. Set to 0 to disable all debug_array publication from this module.
 * Only integer rates are supported.
 *
 * @unit Hz
 * @min 0
 * @max 20
 * @group Hydro Position Control
 */
PARAM_DEFINE_INT32(HY_DBG_RATE, 2);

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
PARAM_DEFINE_FLOAT(HY_V_PID_P, 10.0f);

/**
 * Longitudinal speed PID integral gain.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_V_PID_I, 5.0f);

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
 * limit; the final output remains limited by HY_MIN_THRUST and twice
 * HY_MAX_THRUST because HY_MAX_THRUST is the limit of one motor.
 *
 * @unit N
 * @min 0.0
 * @max 500.0
 * @decimal 2
 * @increment 0.1
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_V_PID_IMAX, 0.5f);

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
PARAM_DEFINE_FLOAT(HY_V_PID_DB, 0.0f);

/**
 * Depth-position PID proportional gain.
 *
 * In PID mode this controller directly outputs Fz in newtons. In Cascaded PID
 * mode it outputs a downward-positive vertical-speed setpoint for the depth
 * velocity inner loop. The gain therefore has mode-dependent output units and
 * must be tuned separately when changing modes.
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_P, 0.5f);

/**
 * Depth-position PID integral gain.
 *
 * The integral output is in newtons in PID mode and in m/s in Cascaded PID
 * mode. Reset occurs automatically when HY_CTRL_METHOD changes.
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_I, 100.0f);

/**
 * Depth-position PID derivative gain.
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
 * Depth-position PID integral-output limit.
 *
 * This limits the I term in newtons in PID mode and in m/s in Cascaded PID
 * mode. Zero disables its separate limit. Final output remains limited by
 * HY_FZ_MIN/HY_FZ_MAX or +/-HY_DP_VEL_MAX according to the selected mode.
 *
 * @min 0.0
 * @max 10.0
 * @decimal 3
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_IMAX, 0.2f);

/**
 * Depth-position PID error deadband.
 *
 * @unit m
 * @min 0.0
 * @max 10.0
 * @decimal 3
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_DB, 0.0f);

/**
 * Depth PID trim-force parameter.
 *
 * The negative of this value is supplied as the depth PID feed-forward input.
 * Direct PID applies it with unit gain. Cascaded PID applies it through
 * HY_DV_PID_FF, so its force contribution is
 * -HY_DV_PID_FF * HY_DP_PID_TRIM. This parameter is ignored by DepthMRAC;
 * HY_G_BAR continues to define the MRAC model trim term independently.
 *
 * @unit N
 * @min -500.0
 * @max 500.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DP_PID_TRIM, 0.0f);

/**
 * Absolute vertical-speed setpoint limit for Cascaded PID mode.
 *
 * This parameter is ignored in direct PID and MRAC modes. The cascaded outer
 * loop output is limited symmetrically to +/- this value. Depth and vertical
 * speed are positive downward.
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
 * Cascaded depth-velocity inner-loop PID proportional gain.
 *
 * The inner loop converts downward-positive vertical-speed error to body-z
 * force in newtons.
 * This parameter is used only when HY_CTRL_METHOD is Cascaded PID.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_P, 0.0f);

/**
 * Cascaded depth-velocity inner-loop PID integral gain.
 *
 * @min 0.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_I, 0.0f);

/**
 * Cascaded depth-velocity inner-loop PID derivative gain.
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
 * Cascaded depth-velocity force feed-forward gain.
 *
 * This gain multiplies the negated HY_DP_PID_TRIM input in Cascaded PID mode.
 * The resulting force contribution is -HY_DV_PID_FF * HY_DP_PID_TRIM.
 *
 * @min -1000.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_FF, 0.0f);

/**
 * Cascaded depth-velocity inner-loop integral-output limit.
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
PARAM_DEFINE_FLOAT(HY_DV_PID_IMAX, 0.0f);

/**
 * Cascaded depth-velocity inner-loop error deadband.
 *
 * @unit m/s
 * @min 0.0
 * @max 10.0
 * @decimal 3
 * @increment 0.01
 * @group Hydro PID
 */
PARAM_DEFINE_FLOAT(HY_DV_PID_DB, 0.0f);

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
 * Net gravity / trim force used by DepthMRAC.
 *
 * Depth PID modes use HY_DP_PID_TRIM instead; changing this parameter does not
 * change their trim force.
 *
 * @unit N
 * @min -500.0
 * @max 500.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_G_BAR, 5.4f);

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
 * Depth MRAC velocity-error Lyapunov weight.
 *
 * Defines q_v in Q=diag(1,q_v). Values below 1 reduce the velocity-error
 * contribution to the adaptive update while keeping Q positive definite.
 * A value of 1 preserves the original Q=I behavior.
 *
 * @min 0.01
 * @max 2.0
 * @decimal 3
 * @increment 0.05
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_QV, 0.3f);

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
 * Depth MRAC Lambda derivative absolute upper bound.
 *
 * Limits the absolute value of Lambda_dot after boundary projection.
 *
 * @min 0.01
 * @max 5000.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_LDOT_MAX, 0.2f);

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
PARAM_DEFINE_FLOAT(HY_D_TMAX, 7.5f);

/**
 * Depth MRAC Theta derivative norm upper bound.
 *
 * Limits the Euclidean norm of [Theta_0_dot, ..., Theta_4_dot] after projection.
 * Lambda_dot is limited separately inside the controller.
 *
 * @min 0.01
 * @max 5000.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_TDOT_MAX, 0.7f);

/**
 * Depth MRAC control-effectiveness learning rate.
 *
 * Gamma gain for the Fz command regressor used to adapt Lambda.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 5000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G0, 0.11f);

/**
 * Depth MRAC linear vertical-speed learning rate.
 *
 * Gamma gain for the vertical-speed regressor w.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 5000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G1, 200.0f);

/**
 * Depth MRAC linear vertical-speed coefficient initial value.
 *
 * Initial value of Theta_0, the adaptive coefficient multiplying the vertical
 * speed regressor w. The controller restores this value whenever DepthMRAC is
 * reset. HY_D_G1 remains the learning rate for this coefficient.
 *
 * @unit N/(m/s)
 * @min -1000.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G1_INITIAL, -0.09f);

/**
 * Depth MRAC quadratic vertical-speed learning rate.
 *
 * Gamma gain for the quadratic vertical-speed regressor w*abs(w).
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 5000.0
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
 * @max 5000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G3, 1000.0f);

/**
 * Depth MRAC quadratic forward-speed coefficient initial value.
 *
 * Initial value of Theta_2, the adaptive coefficient multiplying the
 * u*abs(u) regressor, in N/(m/s)^2. The controller restores this value whenever
 * DepthMRAC is reset. HY_D_G3 remains the learning rate for this coefficient.
 *
 * @min -1000.0
 * @max 1000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G3_INITIAL, -0.5f);

/**
 * Depth MRAC pitch-coupling learning rate.
 *
 * Gamma gain for the forward-speed and pitch-rate regressor u*q.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 5000.0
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
 * @max 5000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_D_G5, 1000.0f);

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
PARAM_DEFINE_FLOAT(HY_V_LAMBDA, 3.0f);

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
 * Speed MRAC Lambda derivative absolute upper bound.
 *
 * Limits the absolute value of Lambda_dot after boundary projection.
 *
 * @min 0.01
 * @max 5000.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_LDOT_MAX, 0.15f);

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
PARAM_DEFINE_FLOAT(HY_V_TMAX, 2.0f);

/**
 * Speed MRAC Theta derivative norm upper bound.
 *
 * Limits the Euclidean norm of [Theta_0_dot, ..., Theta_4_dot] after projection.
 * Lambda_dot is limited separately inside the controller.
 *
 * @min 0.01
 * @max 5000.0
 * @decimal 3
 * @increment 0.1
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_TDOT_MAX, 0.15f);

/**
 * Speed MRAC control-effectiveness learning rate.
 *
 * Gamma gain for the Fx command regressor used to adapt Lambda.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 5000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G0, 0.015f);

/**
 * Speed MRAC linear forward-speed learning rate.
 *
 * Gamma gain for the forward-speed regressor u.
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 5000.0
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
 * @max 5000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G2, 1.5f);

/**
 * Speed MRAC quadratic vertical-speed learning rate.
 *
 * Gamma gain for the quadratic vertical-speed regressor w*abs(w).
 * A value of 0 disables learning for this adaptive state.
 *
 * @min 0.0
 * @max 5000.0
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
 * @max 5000.0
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
 * @max 5000.0
 * @decimal 4
 * @increment 0.01
 * @group Hydro MRAC
 */
PARAM_DEFINE_FLOAT(HY_V_G5, 6.0f);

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
PARAM_DEFINE_FLOAT(HY_MIN_THRUST, -10.0f);

/**
 * Maximum thrust of a single underwater thruster.
 *
 * This is the physical limit of one underwater thruster. HydroPositionControl
 * uses twice this value as the full-authority forward Fx limit, while
 * HydroAllocator uses this value to constrain and normalize each motor.
 *
 * @unit N
 * @min 0.0
 * @decimal 1
 * @increment 0.1
 * @group Hydro Position Control
 */
PARAM_DEFINE_FLOAT(HY_MAX_THRUST, 26.0f);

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
