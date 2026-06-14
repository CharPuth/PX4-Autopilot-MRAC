#pragma once

#include <matrix/math.hpp>
#include <mathlib/mathlib.h>

struct AllocationResidualParams {
	float residual_deadzone_fx{0.0f};
	float residual_deadzone_fz{0.0f};
	float residual_max_fx{10.0f};
	float residual_max_fz{10.0f};
	float residual_filter_tau{0.0f};
	bool residual_filter_enable{false};
	float pch_gain_fx{1.0f};
	float pch_gain_fz{1.0f};
	bool residual_feedback_enable{true};
};

struct AllocationResidualOutput {
	float fx_act{0.f};
	float fz_act{0.f};
	float delta_fx{0.f};
	float delta_fz{0.f};
	float treated_delta_fx{0.f};
	float treated_delta_fz{0.f};
	bool residual_flag{false};
};

struct MAVResidualModelParams {
	float rho{1000.f};
	float wing_kl{5.f};
	float rt_max_thrust{30.f};
	float th_max_gain{2.f};
	float x1{0.f};
	float z1{0.f};
};

class AllocationResidual
{
public:
	AllocationResidual();

	AllocationResidualOutput update(float T1, float T2, float dw1, float dw2, float Fx_cmd, float Fz_cmd,
				       float u, float w, float q, float theta, float dt, const MAVResidualModelParams &mav,
				       const AllocationResidualParams &params);

private:
	void compute_force(float T1, float T2, float dw1, float dw2, float alpha_flow, float qbar, float theta, float &Fx_act,
			  float &Fz_act, const MAVResidualModelParams &mav) const;

	float _filter_state_fx{0.f};
	float _filter_state_fz{0.f};
	bool _filter_initialized{false};
};
