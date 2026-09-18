#include "DepthMRAC.hpp"
#include "lib/algorithm/timer.h"

#include <math.h>

using namespace matrix;

namespace
{
constexpr float kEps = 1e-6f;
constexpr float kMaxUpdateDt = 0.1f; // 控制或自适应步长超过100 ms时，本周期禁止对应状态积分。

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
	_theta_hat{},
	_theta_dot{},
	_xm{},
	_adaptation_error{},
	_current_tracking_error{}
{
	_theta_hat.setZero();
	_theta_hat(0) = 1.0f;
	_theta_dot.setZero();
	_adaptation_error.setAll(NAN);
	_current_tracking_error.setAll(NAN);
}

void DepthMRAC::reset(float h, float nu_h, float G_bar, float g1_initial, float g3_initial)
{
	_dt = 0.f;
	_last_time_us = hrt_absolute_time();    // 一定要更新_last_time_us
	_theta_hat.setZero();
	_theta_hat(0) = 1.0f;
	_theta_hat(1) = PX4_ISFINITE(g1_initial) ? g1_initial : 0.f;
	_theta_hat(3) = PX4_ISFINITE(g3_initial) ? g3_initial : 0.f;
	_theta_hat(5) = PX4_ISFINITE(G_bar) ? G_bar : 0.f;
	_theta_dot.setZero();
	_xm(0) = h;
	_xm(1) = nu_h;
	_adaptation_error.setAll(NAN);
	_current_tracking_error.setAll(NAN);
	_adaptation_error_term = NAN;
	_adaptation_updated = false;
	_adaptation_residual_frozen = false;
	_adaptation_in_deadzone = false;
	_is_initialized = true;
}

float DepthMRAC::get_theta_norm() const
{
	// Theta 范数不包含控制效能估计 Lambda_hat，与 HY_D_TMAX 的投影对象保持一致。
	Vector<float, 5> theta{};

	for (int i = 0; i < 5; i++) {
		theta(i) = _theta_hat(i + 1);
	}

	return theta.norm();
}

float DepthMRAC::compute_baseline(float h, float nu_h, float r_h, float m, const DepthAdpParams &adp) const
{
	if (!PX4_ISFINITE(m) || m <= kEps || adp.omega < kEps || adp.zeta < kEps) {
		return 0.0f;
	}

	const float omega2 = adp.omega * adp.omega;
	const float two_zeta_omega = 2.0f * adp.zeta * adp.omega;
	const float b2 = 1.0f / m;
	const float Kx1 = -omega2 / b2;
	const float Kx2 = -two_zeta_omega / b2;
	const float Kr = omega2 / b2;

	return Kx1 * h + Kx2 * nu_h + Kr * r_h;
}

float DepthMRAC::update(float u, float w, float q, float h, float nu_h, float Fb, float r_h,
			float m, float G_bar, const DepthAdpParams &adp,
			float Fz_min, float Fz_max, float Fz_cmd_prev, float Delta_Fz, float adaptation_dt,
			float h_error_adaptation, float nu_h_error_adaptation, bool adaptation_error_valid)
{
	if (!_is_initialized) {
		reset(h, nu_h, G_bar, adp.h_g1_initial, adp.h_g3_initial);
		return 0;
	}

	_dt = DWT_GetDeltaT(&_last_time_us);
	const float control_dt = (PX4_ISFINITE(_dt) && (_dt > 0.f) && (_dt <= kMaxUpdateDt)) ? _dt : 0.f;
	const float valid_adaptation_dt = (PX4_ISFINITE(adaptation_dt) && (adaptation_dt > 0.f)
					   && (adaptation_dt <= kMaxUpdateDt)) ? adaptation_dt : 0.f;

	const float safe_m = (PX4_ISFINITE(m) && m > kEps) ? m : 1.0f;
	const float safe_omega = (adp.omega > kEps) ? adp.omega : 1.0f;
	const float safe_zeta = (adp.zeta > kEps) ? adp.zeta : 0.5f;

	const float omega2 = safe_omega * safe_omega;
	const float two_zeta_omega = 2.0f * safe_zeta * safe_omega;
	const float B = 1.0f / safe_m;

	// 对参考模型 Lyapunov 方程 A_m^T P + P A_m = -Q 选取 Q=diag(1,q_v)。
	// q_v=1 时严格退化为原有 Q=I；减小 q_v 只降低 B^T*P*e 中速度误差的相对权重。
	const float q_position = 1.0f;
	const float q_velocity = (PX4_ISFINITE(adp.h_q_velocity) && (adp.h_q_velocity > kEps)) ?
				 adp.h_q_velocity : 1.0f;
	const float p12 = q_position / (2.0f * omega2);
	const float p22 = (q_velocity + 2.0f * p12) / (2.0f * two_zeta_omega);
	const float P12 = p12;
	const float P22 = p22;

	const bool adaptive_control_enabled = adp.h_adaptive_enable > 0.5f;
	const bool aligned_error_valid = adaptation_error_valid && PX4_ISFINITE(h_error_adaptation)
					 && PX4_ISFINITE(nu_h_error_adaptation);
	const float Lambda_min = math::max(adp.h_Lambda_min, kEps);
	const float Lambda_max = (adp.h_Lambda_max > Lambda_min) ? adp.h_Lambda_max : Lambda_min;
	const float Lambda_hat = math::max(_theta_hat(0), adp.h_Lambda_min);
	// 基准模式使用标称控制效能 1，确保自适应参数不影响控制输出或参考模型。
	const float effective_lambda = adaptive_control_enabled ? Lambda_hat : 1.f;

	const Vector<float, 5> phi_vec = phi_h(w, u, q);
	_current_tracking_error(0) = h - _xm(0);
	_current_tracking_error(1) = nu_h - _xm(1);
	Vector<float, 2> e_m{};
	// 自适应律的两个误差必须来自同一个窗口平均时刻，禁止混入当前 h、nu_h 或当前参考模型状态。
	e_m(0) = aligned_error_valid ? h_error_adaptation : 0.f;
	e_m(1) = aligned_error_valid ? nu_h_error_adaptation : 0.f;

	if (aligned_error_valid) {
		_adaptation_error = e_m;

	} else {
		_adaptation_error.setAll(NAN);
	}

	_adaptation_error_term = aligned_error_valid ? B * (P12 * e_m(0) + P22 * e_m(1)) : NAN;

	const float safe_delta_fz = PX4_ISFINITE(Delta_Fz) ? Delta_Fz : 0.f;
	// PCH 误差方程中 Lambda 的回归量必须是与残差配对的上一周期有效力，而不是尚未执行的新命令。
	const float Fz_effective_prev = (PX4_ISFINITE(Fz_cmd_prev) && PX4_ISFINITE(Delta_Fz)) ?
					Fz_cmd_prev - Delta_Fz : 0.f;
	Vector<float, 2> xm_dot;
	xm_dot(0) = _xm(1);
	xm_dot(1) = -omega2 * _xm(0) - two_zeta_omega * _xm(1) + omega2 * r_h - B * effective_lambda * safe_delta_fz;
	Vector<float, 2> xm_next = _xm + xm_dot * control_dt;

	_xm = xm_next;

	// adaptive update
	const float err_norm = e_m.norm();
	const bool freeze_on_large = adp.freeze_adaptation_on_large_residual > 0.5f &&
				     (fabsf(safe_delta_fz) > adp.h_large_residual_threshold);
	_adaptation_residual_frozen = freeze_on_large;
	_adaptation_in_deadzone = aligned_error_valid && (err_norm <= adp.h_err_deadzone);

	const bool adaptation_update_enabled = adaptive_control_enabled
					       && (err_norm > adp.h_err_deadzone)
					       && !freeze_on_large
					       && aligned_error_valid
					       && (valid_adaptation_dt > 0.f);
	_adaptation_updated = adaptation_update_enabled;

	Vector<float, 6> theta_dot{};
	theta_dot.setZero();

	if (adaptation_update_enabled) {
		const float error_term = _adaptation_error_term;
		Vector<float, 6> phi_a{};
		phi_a(0) = Fz_effective_prev;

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
			theta_dot(0) = math::constrain(y_lambda, -adp.h_Lambda_dot_max, adp.h_Lambda_dot_max);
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
			Vector<float, 5> proj{};

			for (int i = 0; i < 5; i++) {
				proj(i) = y_theta(i) - _theta_hat(i + 1) * inner_prod / scale;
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

	if (valid_adaptation_dt > 0.f) {
		// 只在有效物理样本周期刷新遥测缓存，避免2 Hz调试消息因采样相位只读到100 Hz空周期的零值。
		_theta_dot = theta_dot;

	} else if (PX4_ISFINITE(adaptation_dt) && (adaptation_dt > 0.f)) {
		// 明确收到但拒绝了过大时间步时发布零，不能继续显示上一次导数。
		_theta_dot.setZero();
	}

	// 参数只使用本周期局部导数积分；遥测缓存是否保持不影响控制器状态。
	_theta_hat = _theta_hat + theta_dot * valid_adaptation_dt;

	// post projection
	_theta_hat(0) = math::constrain(_theta_hat(0), Lambda_min, Lambda_max);
	Vector<float, 5> theta_vec{};

	for (int i = 0; i < 5; i++) {
		theta_vec(i) = _theta_hat(i + 1);
	}

	theta_vec = limit_norm(theta_vec, adp.h_Theta_max);

	for (int i = 0; i < 5; i++) {
		_theta_hat(i + 1) = theta_vec(i);
	}

	// 本周期命令在参数积分和投影之后生成，避免再多延迟一个控制周期。
	const float Lambda_for_command = math::max(_theta_hat(0), Lambda_min);
	float dot_theta_phi = 0.0f;

	if (adaptive_control_enabled) {
		for (int i = 0; i < 5; i++) {
			dot_theta_phi += _theta_hat(i + 1) * phi_vec(i);
		}
	}

	// 关闭自适应时最终未限幅输出保持为 Fb；开启后才叠加 Lambda/Theta 补偿。
	const float Fz_cmd_uncapped = adaptive_control_enabled ?
				      (Fb - dot_theta_phi) / Lambda_for_command : Fb;
	const float Fz_cmd = math::constrain(Fz_cmd_uncapped, Fz_min, Fz_max);

	return Fz_cmd;
}
