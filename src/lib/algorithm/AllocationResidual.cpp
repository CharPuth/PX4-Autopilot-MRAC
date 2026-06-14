#include "AllocationResidual.hpp"

#include <cmath>

#include <mathlib/mathlib.h>

namespace
{
constexpr float kEps = 1e-6f;
}

AllocationResidual::AllocationResidual() = default;

AllocationResidualOutput AllocationResidual::update(float T1, float T2, float dw1, float dw2, float Fx_cmd, float Fz_cmd,
						  float u, float w, float q, float theta, float dt, const MAVResidualModelParams &mav,
						  const AllocationResidualParams &params)
{
	AllocationResidualOutput out{};

	const float u1 = u + q * mav.z1;
	const float w1 = w - q * mav.x1;
	const float V = sqrtf(u1 * u1 + w1 * w1);
	const float qbar = 0.5f * mav.rho * (V * V + 1.0e-6f);
	const float alpha_flow = (fabsf(u1) < 1.0e-6f) ? copysignf(1.57079632679f, w1) : atan2f(w1, u1);

	compute_force(T1, T2, dw1, dw2, alpha_flow, qbar, theta, out.fx_act, out.fz_act, mav);

	const float delta_fx_raw = out.fx_act - Fx_cmd;
	const float delta_fz_raw = out.fz_act - Fz_cmd;

	const float delta_fx_abs = fabsf(delta_fx_raw);
	const float delta_fz_abs = fabsf(delta_fz_raw);
	const float sign_fx = (delta_fx_raw > 0.f) ? 1.f : ((delta_fx_raw < 0.f) ? -1.f : 0.f);
	const float sign_fz = (delta_fz_raw > 0.f) ? 1.f : ((delta_fz_raw < 0.f) ? -1.f : 0.f);

	out.delta_fx = (delta_fx_abs <= params.residual_deadzone_fx) ? 0.0f : sign_fx * (delta_fx_abs - params.residual_deadzone_fx);
	out.delta_fz = (delta_fz_abs <= params.residual_deadzone_fz) ? 0.0f : sign_fz * (delta_fz_abs - params.residual_deadzone_fz);
	out.residual_flag = (fabsf(out.delta_fx) > kEps) || (fabsf(out.delta_fz) > kEps);

	const float delta_fx_limited = math::constrain(out.delta_fx, -params.residual_max_fx, params.residual_max_fx);
	const float delta_fz_limited = math::constrain(out.delta_fz, -params.residual_max_fz, params.residual_max_fz);

	if (params.residual_filter_enable && dt > 0.0f) {
		const float tau = math::max(params.residual_filter_tau, 0.0f);
		const float alpha = (tau > 0.0f) ? (dt / (tau + dt)) : 1.0f;

		if (!_filter_initialized) {
			_filter_state_fx = delta_fx_limited;
			_filter_state_fz = delta_fz_limited;
			_filter_initialized = true;

		} else {
			_filter_state_fx = _filter_state_fx + alpha * (delta_fx_limited - _filter_state_fx);
			_filter_state_fz = _filter_state_fz + alpha * (delta_fz_limited - _filter_state_fz);
		}

		out.treated_delta_fx = _filter_state_fx;
		out.treated_delta_fz = _filter_state_fz;
	} else {
		out.treated_delta_fx = delta_fx_limited;
		out.treated_delta_fz = delta_fz_limited;
	}

	out.treated_delta_fx *= params.pch_gain_fx;
	out.treated_delta_fz *= params.pch_gain_fz;

	if (!params.residual_feedback_enable) {
		out.treated_delta_fx = 0.0f;
		out.treated_delta_fz = 0.0f;
	}

	return out;
}

void AllocationResidual::compute_force(float T1, float T2, float dw1, float dw2, float alpha_flow, float qbar, float theta, float &Fx_act,
				      float &Fz_act, const MAVResidualModelParams &mav) const
{
	const float alpha1 = dw1 + alpha_flow;
	const float alpha2 = dw2 + alpha_flow;

	auto wing_module_force = [&](float T, float alpha, float dw, float &fx_out, float &fz_out) {
		const float f_l = qbar * mav.wing_kl * alpha;
		const float f_d = qbar * mav.rt_max_thrust * (mav.th_max_gain + alpha * alpha);
		const float fx_w = T * cosf(alpha) + f_l * sinf(alpha) - f_d * cosf(alpha);
		const float fz_w = -T * sinf(alpha) - f_l * cosf(alpha) - f_d * sinf(alpha);

		const float f_x = cosf(dw) * fx_w + sinf(dw) * fz_w;
		const float f_z = -sinf(dw) * fx_w + cosf(dw) * fz_w;
		fx_out = f_x;
		fz_out = f_z;
	};

	float f1_x{}, f1_z{};
	float f2_x{}, f2_z{};
	wing_module_force(T1, alpha1, dw1, f1_x, f1_z);
	wing_module_force(T2, alpha2, dw2, f2_x, f2_z);

	const float fxb = f1_x + f2_x;
	const float fzb = f1_z + f2_z;

	Fx_act = fxb * cosf(theta) + fzb * sinf(theta);
	Fz_act = fzb * cosf(theta) - fxb * sinf(theta);
}
