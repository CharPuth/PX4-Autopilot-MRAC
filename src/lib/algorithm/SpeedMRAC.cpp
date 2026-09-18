#include "SpeedMRAC.hpp"
#include "lib/algorithm/timer.h"
#include <math.h>

using namespace matrix;

namespace
{
constexpr float kEps = 1e-6f;
constexpr float kMaxUpdateDt = 0.1f; // 控制或自适应步长超过100 ms时，本周期禁止对应状态积分。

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
	_xm(0.f),
	_theta_hat{},
	_theta_dot{}
{
	_theta_hat.setZero();
	_theta_hat(0) = 1.0f;
	_theta_dot.setZero();
}

void SpeedMRAC::reset(float V)
{
	_dt = 0.f;
	_last_time_us = hrt_absolute_time();
	_xm = V;
	_theta_hat.setZero();
	_theta_hat(0) = 1.0f;
	_theta_dot.setZero();
	_is_initialized = true;
}

float SpeedMRAC::get_theta_norm() const
{
	// Theta 范数不包含控制效能估计 Lambda_hat，与 HY_V_TMAX 的投影对象保持一致。
	Vector<float, 5> theta{};

	for (int i = 0; i < 5; i++) {
		theta(i) = _theta_hat(i + 1);
	}

	return theta.norm();
}

float SpeedMRAC::compute_baseline(float V, float r_v, float m, const AdpParams &adp) const
{
	if (!PX4_ISFINITE(m) || m <= kEps || adp.lambda < kEps) {
		return 0.0f;
	}

	const float Am = -adp.lambda;
	const float Bm = adp.lambda;
	const float B = 1.0f / m;

	return (Am / B) * V + (Bm / B) * r_v;
}

float SpeedMRAC::update(float u, float w, float q, float Fb, float r_v,
			float m, const AdpParams &adp,
			float Fx_min, float Fx_max, float Fx_cmd_prev, float Delta_Fx, float adaptation_dt)
{
	if (!_is_initialized) {
		const float V = u;
		reset(V);
		return 0;
	}

	const float V = u;
	_dt = DWT_GetDeltaT(&_last_time_us);
	const float control_dt = (PX4_ISFINITE(_dt) && (_dt > 0.f) && (_dt <= kMaxUpdateDt)) ? _dt : 0.f;
	const float valid_adaptation_dt = (PX4_ISFINITE(adaptation_dt) && (adaptation_dt > 0.f)
					   && (adaptation_dt <= kMaxUpdateDt)) ? adaptation_dt : 0.f;

	const float safe_m = (PX4_ISFINITE(m) && m > kEps) ? m : 1.0f;
	const float safe_lambda = (adp.lambda > kEps) ? adp.lambda : 1.0f;

	const float Am = -safe_lambda;
	const float Bm = safe_lambda;
	const float B = 1.0f / safe_m;

	const float P = 1.0f / (2.0f * safe_lambda);

	const bool adaptive_control_enabled = adp.v_adaptive_enable > 0.5f;
	const float Lambda_min = math::max(adp.v_Lambda_min, kEps);
	const float Lambda_max = (adp.v_Lambda_max > Lambda_min) ? adp.v_Lambda_max : Lambda_min;
	const float Lambda_hat = math::max(_theta_hat(0), adp.v_Lambda_min);
	// 基准模式使用标称控制效能 1，确保自适应参数不影响控制输出或参考模型。
	const float effective_lambda = adaptive_control_enabled ? Lambda_hat : 1.f;

	const Vector<float, 5> phi_vec = phi_v(u, w, q);
	const float e_m = V - _xm;
	const float safe_delta_fx = PX4_ISFINITE(Delta_Fx) ? Delta_Fx : 0.f;
	// PCH 误差方程中 Lambda 的回归量必须是与残差配对的上一周期有效力，而不是尚未执行的新命令。
	const float Fx_effective_prev = (PX4_ISFINITE(Fx_cmd_prev) && PX4_ISFINITE(Delta_Fx)) ?
					Fx_cmd_prev - Delta_Fx : 0.f;
	float xm_dot = Am * _xm + Bm * r_v - B * effective_lambda * safe_delta_fx;
	float xm_next = _xm + xm_dot * control_dt;

	_xm = xm_next;

	const float err_norm = fabsf(e_m);
	const bool freeze_on_large = adp.freeze_adaptation_on_large_residual > 0.5f &&
				     (fabsf(safe_delta_fx) > adp.v_large_residual_threshold);

	const bool adaptation_update_enabled = adaptive_control_enabled
					       && (err_norm > adp.v_err_deadzone)
					       && !freeze_on_large
					       && (valid_adaptation_dt > 0.f);

	Vector<float, 6> theta_dot{};
	theta_dot.setZero();

	if (adaptation_update_enabled) {
		const float error_term = B * P * e_m;
		Vector<float, 6> phi_a{};
		phi_a(0) = Fx_effective_prev;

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
			theta_dot(0) = math::constrain(y_lambda, -adp.v_Lambda_dot_max, adp.v_Lambda_dot_max);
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

	if (valid_adaptation_dt > 0.f) {
		// 只在有效物理样本周期刷新遥测缓存，避免2 Hz调试消息因采样相位只读到100 Hz空周期的零值。
		_theta_dot = theta_dot;

	} else if (PX4_ISFINITE(adaptation_dt) && (adaptation_dt > 0.f)) {
		// 明确收到但拒绝了过大时间步时发布零，不能继续显示上一次导数。
		_theta_dot.setZero();
	}

	// 参数只使用本周期局部导数积分；遥测缓存是否保持不影响控制器状态。
	_theta_hat = _theta_hat + theta_dot * valid_adaptation_dt;
	_theta_hat(0) = math::constrain(_theta_hat(0), Lambda_min, Lambda_max);

	Vector<float, 5> theta_tail{};

	for (int i = 0; i < 5; i++) {
		theta_tail(i) = _theta_hat(i + 1);
	}

	theta_tail = limit_norm(theta_tail, adp.v_Theta_max);

	for (int i = 0; i < 5; i++) {
		_theta_hat(i + 1) = theta_tail(i);
	}

	// 本周期命令在参数积分和投影之后生成，避免再多延迟一个控制周期。
	const float Lambda_for_command = math::max(_theta_hat(0), Lambda_min);
	float dot_theta_phi = 0.0f;

	if (adaptive_control_enabled) {
		for (int i = 0; i < 5; i++) {
			dot_theta_phi += _theta_hat(i + 1) * phi_vec(i);
		}
	}

	const float Fx_cmd_uncapped = adaptive_control_enabled ?
				      (Fb - dot_theta_phi) / Lambda_for_command : Fb;
	const float Fx_cmd = math::constrain(Fx_cmd_uncapped, Fx_min, Fx_max);

	return Fx_cmd;
}
