#include "SpeedMRAC.hpp"

#include <math.h>

using namespace matrix;

namespace
{
constexpr float kEps = 1e-6f;

float saturate(float x, float min_v, float max_v)
{
	return math::constrain(x, min_v, max_v);
}

Vector<float, 5> phi_v(float u, float w, float q)
{
	Vector<float, 5> phi;
	phi(0) = u;
	phi(1) = u * fabsf(u);
	phi(2) = w * fabsf(w);
	phi(3) = w * q;
	phi(4) = 1.0f;
	return phi;
}

Vector<float, 5> limit_norm(const Vector<float, 5> &x, float max_n)
{
	const float n = x.norm();

	if ((max_n > 0.f) && PX4_ISFINITE(n) && (n > max_n)) {
		return x * (max_n / n);
	}

	return x;
}
}

SpeedMRAC::SpeedMRAC() :
	_is_initialized(false),
	_xm(0.f),
	_theta_hat{},
	_vh_last(NAN)
{
	_theta_hat.setZero();
}

float SpeedMRAC::compute_baseline(float V, float r_v, const MAVParams &mav, const AdpParams &adp) const
{
	if (!PX4_ISFINITE(mav.m) || mav.m <= kEps || adp.lambda < kEps) {
		return 0.0f;
	}

	const float Am = -adp.lambda;
	const float Bm = adp.lambda;
	const float B = 1.0f / mav.m;

	return (Am / B) * V + (Bm / B) * r_v;
}

float SpeedMRAC::update(float u, float w, float q, float Fb, float r_v, float dt,
			const MAVParams &mav, const AdpParams &adp,
			float Fx_min, float Fx_max, float Delta_Fx_pch)
{
	if (!PX4_ISFINITE(dt) || dt <= 0.f) {
		dt = 0.f;
	}

	const float safe_m = (PX4_ISFINITE(mav.m) && mav.m > kEps) ? mav.m : 1.0f;
	const float safe_lambda = (adp.lambda > kEps) ? adp.lambda : 1.0f;

	const float Am = -safe_lambda;
	const float Bm = safe_lambda;
	const float B = 1.0f / safe_m;

	const float P = 1.0f / (2.0f * safe_lambda);
	const float V = sqrtf(u * u + w * w);

	if (!_is_initialized) {
		_xm = V;
		_theta_hat(0) = 1.0f;
		_theta_hat(1) = 0.0f;
		_theta_hat(2) = 0.0f;
		_theta_hat(3) = 0.0f;
		_theta_hat(4) = 0.0f;
		_theta_hat(5) = 0.0f;
		_vh_last = r_v;
		_is_initialized = true;
	}

	const bool reset_on_ref_change = adp.v_reset_on_ref_change > 0.5f;
	if (reset_on_ref_change && PX4_ISFINITE(_vh_last) && (fabsf(r_v - _vh_last) > 1e-6f)) {
		_theta_hat(0) = 1.0f;
		_theta_hat(1) = 0.0f;
		_theta_hat(2) = 0.0f;
		_theta_hat(3) = 0.0f;
		_theta_hat(4) = 0.0f;
		_theta_hat(5) = 0.0f;
		_xm = V;
	}
	_vh_last = r_v;

	const float Lambda_hat = math::max(_theta_hat(0), adp.v_Lambda_min);

	const Vector<float, 5> phi_vec = phi_v(u, w, q);
	float dot_theta_phi = 0.0f;
	for (int i = 0; i < 5; i++) {
		dot_theta_phi += _theta_hat(i + 1) * phi_vec(i);
	}
	float Fx_cmd_uncapped = (1.0f / Lambda_hat) * Fb - (1.0f / Lambda_hat) * dot_theta_phi;
	float Fx_cmd = saturate(Fx_cmd_uncapped, Fx_min, Fx_max);

	// PCH residual direction gate.
	float Delta_Fx = 0.0f;
	float Delta_Fx_raw = Delta_Fx_pch;
	if (adp.v_residual_max > 0.f) {
		Delta_Fx_raw = saturate(Delta_Fx_raw, -adp.v_residual_max, adp.v_residual_max);
	}

	const float ref_error = r_v - _xm;
	if (fabsf(ref_error) > adp.v_pch_error_deadzone) {
		if ((ref_error * Delta_Fx_raw) < 0.f) {
			Delta_Fx = Delta_Fx_raw;
		}
	}

	const float e_m = V - _xm;
	float xm_dot = Am * _xm + Bm * r_v + B * Delta_Fx;
	float xm_next = _xm + xm_dot * dt;

	if ((r_v - _xm) * (r_v - xm_next) < 0.f) {
		xm_next = r_v;
	}
	_xm = xm_next;

	const float Lambda_min = math::max(adp.v_Lambda_min, kEps);
	const float Lambda_max = (adp.v_Lambda_max > Lambda_min) ? adp.v_Lambda_max : Lambda_min;
	const float err_norm = fabsf(e_m);
	const bool freeze_on_large = adp.freeze_adaptation_on_large_residual > 0.5f &&
				     (fabsf(Delta_Fx) > adp.v_large_residual_threshold);

	bool adaptive_enable = (adp.v_adaptive_enable > 0.5f) &&
			      (err_norm > adp.v_err_deadzone) &&
			      (!freeze_on_large);

	Vector<float, 6> theta_dot{};
	theta_dot.setZero();

	if (adaptive_enable && dt > 0.f) {
		const float error_term = B * P * e_m;
		Vector<float, 6> phi_a{};
		phi_a(0) = Fx_cmd;
		for (int i = 0; i < 5; i++) {
			phi_a(i + 1) = phi_vec(i);
		}

		Vector<float, 6> y{};
		for (int i = 0; i < 6; i++) {
			y(i) = adp.Gamma_diag(i) * phi_a(i) * error_term;
		}

		const float y_lambda = y(0);
		if ((Lambda_hat <= Lambda_min && y_lambda < 0.f) || (Lambda_hat >= Lambda_max && y_lambda > 0.f)) {
			theta_dot(0) = 0.f;
		} else {
			theta_dot(0) = saturate(y_lambda, -adp.v_Lambda_dot_max, adp.v_Lambda_dot_max);
		}

		Vector<float, 5> theta_hat_vec{};
		for (int i = 0; i < 5; i++) {
			theta_hat_vec(i) = _theta_hat(i + 1);
		}
		const float norm_Theta = theta_hat_vec.norm();
		float inner_prod = _theta_hat(1) * y(1) + _theta_hat(2) * y(2) + _theta_hat(3) * y(3) + _theta_hat(4) * y(4) +
				   _theta_hat(5) * y(5);

		for (int i = 0; i < 5; i++) {
			const int idx = i + 1;
			theta_dot(idx) = y(idx);
		}

		Vector<float, 5> y_theta{};
		for (int i = 0; i < 5; i++) {
			y_theta(i) = y(i + 1);
		}
		if ((norm_Theta >= adp.v_Theta_max) && (inner_prod > 0.f) && (norm_Theta > kEps)) {
			const float proj_denom = norm_Theta * norm_Theta;
			const float proj_num = inner_prod;
			Vector<float, 5> proj{};
			for (int i = 0; i < 5; i++) {
				proj(i) = y_theta(i) - _theta_hat(i + 1) * proj_num / proj_denom;
			}

			Vector<float, 5> proj_limited = limit_norm(proj, adp.v_Theta_dot_max);
			for (int i = 0; i < 5; i++) {
				theta_dot(i + 1) = proj_limited(i);
			}
		} else {
			Vector<float, 5> dot_limited{};
			for (int i = 0; i < 5; i++) {
				dot_limited(i) = theta_dot(i + 1);
			}
			dot_limited = limit_norm(dot_limited, adp.v_Theta_dot_max);
			for (int i = 0; i < 5; i++) {
				theta_dot(i + 1) = dot_limited(i);
			}
		}
	}

	_theta_hat = _theta_hat + theta_dot * dt;
	_theta_hat(0) = saturate(_theta_hat(0), Lambda_min, Lambda_max);

	Vector<float, 5> theta_tail{};
	for (int i = 0; i < 5; i++) {
		theta_tail(i) = _theta_hat(i + 1);
	}
	theta_tail = limit_norm(theta_tail, adp.v_Theta_max);
	for (int i = 0; i < 5; i++) {
		_theta_hat(i + 1) = theta_tail(i);
	}

	return Fx_cmd;
}
