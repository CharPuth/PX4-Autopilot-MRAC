#include "DepthMRAC.hpp"

#include <math.h>

using namespace matrix;

namespace
{
constexpr float kEps = 1e-6f;

float saturate(float x, float min_v, float max_v)
{
	return math::constrain(x, min_v, max_v);
}

Vector<float, 5> phi_h(float w, float u, float q)
{
	Vector<float, 5> phi;
	phi(0) = w;
	phi(1) = w * fabsf(w);
	phi(2) = u * fabsf(u);
	phi(3) = u * q;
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

DepthMRAC::DepthMRAC() :
	_is_initialized(false),
	_theta_hat{},
	_xm{},
	_r_h_last(NAN)
{
	_theta_hat.setZero();
	_xm.setZero();
}

float DepthMRAC::compute_baseline(float h, float nu_h, float r_h, const MAVParams &mav, const DepthAdpParams &adp) const
{
	if (!PX4_ISFINITE(mav.m) || mav.m <= kEps || adp.omega < kEps || adp.zeta < kEps) {
		return 0.0f;
	}

	const float omega2 = adp.omega * adp.omega;
	const float two_zeta_omega = 2.0f * adp.zeta * adp.omega;
	const float b2 = 1.0f / mav.m;
	const float Kx1 = -omega2 / b2;
	const float Kx2 = -two_zeta_omega / b2;
	const float Kr = omega2 / b2;

	return Kx1 * h + Kx2 * nu_h + Kr * r_h;
}

float DepthMRAC::update(float u, float w, float q, float h, float nu_h, float Fb, float r_h, float dt,
			const MAVParams &mav, const DepthAdpParams &adp,
			float Fz_min, float Fz_max, float Delta_Fz_pch)
{
	if (!PX4_ISFINITE(dt) || dt <= 0.f) {
		dt = 0.f;
	}

	const float safe_m = (PX4_ISFINITE(mav.m) && mav.m > kEps) ? mav.m : 1.0f;
	const float safe_omega = (adp.omega > kEps) ? adp.omega : 1.0f;
	const float safe_zeta = (adp.zeta > kEps) ? adp.zeta : 0.5f;

	const float omega2 = safe_omega * safe_omega;
	const float two_zeta_omega = 2.0f * safe_zeta * safe_omega;
	const float B = 1.0f / safe_m;

	const float p12 = 1.0f / (2.0f * omega2);
	const float p22 = (1.0f + 2.0f * p12) / (2.0f * two_zeta_omega);
	const float P12 = p12;
	const float P22 = p22;

	if (!_is_initialized) {
		_xm(0) = h;
		_xm(1) = nu_h;
		_theta_hat(0) = 1.0f;
		_theta_hat(5) = mav.G_bar;
		_r_h_last = r_h;
		_is_initialized = true;
	}

	// Optional: reset once when reference changes significantly.
	const bool reset_on_ref_change = adp.h_reset_on_ref_change > 0.5f;
	if (reset_on_ref_change && PX4_ISFINITE(_r_h_last) && (fabsf(r_h - _r_h_last) > 1e-6f)) {
		_theta_hat(0) = 1.0f;
		_theta_hat(1) = 0.0f;
		_theta_hat(2) = 0.0f;
		_theta_hat(3) = 0.0f;
		_theta_hat(4) = 0.0f;
		_theta_hat(5) = mav.G_bar;
		_xm(0) = h;
		_xm(1) = nu_h;
	}
	_r_h_last = r_h;

	const float Lambda_hat = math::max(_theta_hat(0), adp.h_Lambda_min);

	// Baseline + uncertainty compensation
	const Vector<float, 5> phi_vec = phi_h(w, u, q);
	float dot_theta_phi = 0.0f;
	for (int i = 0; i < 5; i++) {
		dot_theta_phi += _theta_hat(i + 1) * phi_vec(i);
	}
	float Fz_cmd_uncapped = (1.0f / Lambda_hat) * Fb - (1.0f / Lambda_hat) * dot_theta_phi;
	float Fz_cmd = saturate(Fz_cmd_uncapped, Fz_min, Fz_max);

	// PCH/anti-windup residual used only if it reduces distance to r_h.
	float Delta_Fz = 0.0f;
	if (dt > 0.f) {
		float Delta_Fz_raw = Delta_Fz_pch;
		if (adp.h_residual_max > 0.f) {
			Delta_Fz_raw = saturate(Delta_Fz_raw, -adp.h_residual_max, adp.h_residual_max);
		}

		const float ref_error = r_h - _xm(0);
		if (fabsf(ref_error) > adp.h_pch_error_deadzone) {
			if ((ref_error * Delta_Fz_raw) < 0.f) {
				Delta_Fz = Delta_Fz_raw;
			}
		}
	}

	Vector<float, 2> e_m{};
	e_m(0) = h - _xm(0);
	e_m(1) = nu_h - _xm(1);

	Vector<float, 2> xm_dot;
	xm_dot(0) = _xm(1);
	xm_dot(1) = -omega2 * _xm(0) - two_zeta_omega * _xm(1) + omega2 * r_h + B * Delta_Fz;
	Vector<float, 2> xm_next = _xm + xm_dot * dt;

	// overshoot suppression
	if ((r_h - _xm(0)) * (r_h - xm_next(0)) < 0.f) {
		xm_next(0) = r_h;
		xm_next(1) = 0.0f;
	}
	_xm = xm_next;

	// adaptive update
	const float Lambda_min = math::max(adp.h_Lambda_min, kEps);
	const float Lambda_max = (adp.h_Lambda_max > Lambda_min) ? adp.h_Lambda_max : Lambda_min;
	const float err_norm = e_m.norm();
	const bool freeze_on_large = adp.freeze_adaptation_on_large_residual > 0.5f &&
				     (fabsf(Delta_Fz) > adp.h_large_residual_threshold);

	bool adaptive_enable = (adp.h_adaptive_enable > 0.5f) &&
			      (err_norm > adp.h_err_deadzone) &&
			      (!freeze_on_large);

	Vector<float, 6> theta_dot{};
	theta_dot.setZero();

	if (adaptive_enable && dt > 0.f) {
		const float error_term = B * (P12 * e_m(0) + P22 * e_m(1));
		Vector<float, 6> phi_a{};
		phi_a(0) = Fz_cmd;
		for (int i = 0; i < 5; i++) {
			phi_a(i + 1) = phi_vec(i);
		}

		Vector<float, 6> y;
		for (int i = 0; i < 6; i++) {
			y(i) = adp.Gamma_diag(i) * phi_a(i) * error_term;
		}

		const float y_lambda = y(0);
		if ((Lambda_hat <= Lambda_min && y_lambda < 0.f) || (Lambda_hat >= Lambda_max && y_lambda > 0.f)) {
			theta_dot(0) = 0.f;
		} else {
			theta_dot(0) = saturate(y_lambda, -adp.h_Lambda_dot_max, adp.h_Lambda_dot_max);
		}

		Vector<float, 5> theta_hat_vec{};
		for (int i = 0; i < 5; i++) {
			theta_hat_vec(i) = _theta_hat(i + 1);
		}
		const float norm_Theta = theta_hat_vec.norm();
		const float inner_prod = _theta_hat(1) * y(1) + _theta_hat(2) * y(2) + _theta_hat(3) * y(3) + _theta_hat(4) * y(4) +
					_theta_hat(5) * y(5);

		for (int i = 0; i < 5; i++) {
			const int idx = i + 1;
			theta_dot(idx) = y(idx);
		}

		Vector<float, 5> y_theta{};
		for (int i = 0; i < 5; i++) {
			y_theta(i) = y(i + 1);
		}
		if ((norm_Theta >= adp.h_Theta_max) && (inner_prod > 0.f) && (norm_Theta > kEps)) {
			const float scale = norm_Theta * norm_Theta;
			const float theta_dot_proj = _theta_hat(1) * y(1) + _theta_hat(2) * y(2) + _theta_hat(3) * y(3) + _theta_hat(4) * y(4) +
						     _theta_hat(5) * y(5);
			Vector<float, 5> proj{};
			for (int i = 0; i < 5; i++) {
				proj(i) = y_theta(i) - _theta_hat(i + 1) * theta_dot_proj / scale;
			}
			Vector<float, 5> proj_limited = limit_norm(proj, adp.h_Theta_dot_max);
			for (int i = 0; i < 5; i++) {
				theta_dot(i + 1) = proj_limited(i);
			}
		} else {
			Vector<float, 5> theta_dot_limited{};
			for (int i = 0; i < 5; i++) {
				theta_dot_limited(i) = theta_dot(i + 1);
			}
			theta_dot_limited = limit_norm(theta_dot_limited, adp.h_Theta_dot_max);
			for (int i = 0; i < 5; i++) {
				theta_dot(i + 1) = theta_dot_limited(i);
			}
		}
	}

	_theta_hat = _theta_hat + theta_dot * dt;

	// post projection
	_theta_hat(0) = saturate(_theta_hat(0), Lambda_min, Lambda_max);
	Vector<float, 5> theta_vec{};
	for (int i = 0; i < 5; i++) {
		theta_vec(i) = _theta_hat(i + 1);
	}
	theta_vec = limit_norm(theta_vec, adp.h_Theta_max);
	for (int i = 0; i < 5; i++) {
		_theta_hat(i + 1) = theta_vec(i);
	}

	return Fz_cmd;
}
