/*
 * @Date: 2026-06-22
 * @description: Generic IMU + mocap-position Kalman filter with lever-arm state.
 */
#include "Kalman.hpp"

#include <lib/mathlib/mathlib.h>

/**
 * @brief 清空滤波器状态和协方差，并回到未初始化状态。
 *
 * @usage 外部检测到传感器流中断、时间戳异常或坐标系重置时调用。
 */
void Kalman::reset()
{
	_x.zero();
	_P.zero();
	_position.zero();
	_velocity.zero();
	_accel_bias.zero();
	_lever_arm.zero();
	_last_position_innovation.zero();
	_last_position_chi2 = 0.f;
	_initialized = false;
}

/**
 * @brief 使用初始动捕位姿、速度和加速度零偏建立 12 维状态。
 *
 * @param position 初始动捕刚体原点位置 p_WR，单位 m。
 * @param R_rigid_to_world 动捕刚体系 R 到世界系 W 的旋转矩阵。
 * @param velocity 初始世界系速度，单位 m/s。
 * @param accel_bias 初始 body/IMU 系加速度零偏，单位 m/s^2。
 * @param params 初始协方差参数；标准差会在调用方或本函数内按下限保护。
 *
 * @usage 第一帧可靠动捕位姿到来时调用。若速度未知，通常传零速度，并把 init_vel_std 调大。
 */
void Kalman::reset(const matrix::Vector3f &position, const matrix::Dcmf &R_rigid_to_world, const matrix::Vector3f &velocity,
		   const matrix::Vector3f &accel_bias, const Params &params)
{
	_x.zero();

	const matrix::Vector3f lever_arm = params.lever_arm_RI_R; // 初始杆臂 r_RI_R，表达在刚体系 R，单位 m
	const matrix::Vector3f imu_position = position + R_rigid_to_world * lever_arm; // p_WI = p_WR + R_WR * r_RI_R

	_x(0) = imu_position(0);
	_x(1) = imu_position(1);
	_x(2) = imu_position(2);
	_x(3) = velocity(0);
	_x(4) = velocity(1);
	_x(5) = velocity(2);
	_x(6) = accel_bias(0);
	_x(7) = accel_bias(1);
	_x(8) = accel_bias(2);
	_x(9) = lever_arm(0);
	_x(10) = lever_arm(1);
	_x(11) = lever_arm(2);

	_P.zero();

	const float init_pos_var = math::max(params.init_pos_std, 0.0001f) * math::max(params.init_pos_std, 0.0001f);
	const float init_vel_var = math::max(params.init_vel_std, 0.001f) * math::max(params.init_vel_std, 0.001f);
	const float init_bias_var = math::max(params.init_bias_std, 0.001f) * math::max(params.init_bias_std, 0.001f);
	const float init_lever_var = math::max(params.init_lever_std, 0.0001f) * math::max(params.init_lever_std, 0.0001f);

	for (uint8_t axis = 0; axis < 3; axis++) {
		_P(axis, axis) = init_pos_var;         // position 初始方差，单位 m^2
		_P(axis + 3, axis + 3) = init_vel_var; // velocity 初始方差，单位 (m/s)^2
		_P(axis + 6, axis + 6) = init_bias_var;// accel bias 初始方差，单位 (m/s^2)^2
		_P(axis + 9, axis + 9) = init_lever_var; // lever arm 初始方差，单位 m^2
	}

	_last_position_innovation.zero();
	_last_position_chi2 = 0.f;
	_initialized = true;
	exportState();
}

/**
 * @brief 执行一步 IMU 预测：用加速度推进位置/速度，并传播协方差。
 *
 * @param dt 预测步长，单位 s。
 * @param accel_body body/IMU 系加速度计读数，包含重力，单位 m/s^2。
 * @param R_imu_to_world body/IMU 到世界系的旋转矩阵。
 * @param params 过程噪声和世界系重力参数。
 * @return true 表示预测完成；false 表示未初始化或输入非法。
 *
 * @usage 调用方应先把外部 IMU 坐标系转换到 body/IMU 系，并保证 R_imu_to_world 与 accel_body 同时刻。
 */
bool Kalman::predict(float dt, const matrix::Vector3f &accel_body, const matrix::Dcmf &R_imu_to_world,
		     const Params &params)
{
	if (!_initialized || !PX4_ISFINITE(dt) || (dt <= 0.f) || !vectorFinite(accel_body) || !vectorFinite(params.gravity)) {
		return false;
	}

	const matrix::Vector3f bias(_x(6), _x(7), _x(8)); // 当前加速度零偏估计，body/IMU 系，单位 m/s^2
	const matrix::Vector3f accel_world = R_imu_to_world * (accel_body - bias) + params.gravity; // 世界系线加速度

	_x(0) += _x(3) * dt + 0.5f * accel_world(0) * dt * dt;
	_x(1) += _x(4) * dt + 0.5f * accel_world(1) * dt * dt;
	_x(2) += _x(5) * dt + 0.5f * accel_world(2) * dt * dt;
	_x(3) += accel_world(0) * dt;
	_x(4) += accel_world(1) * dt;
	_x(5) += accel_world(2) * dt;

	matrix::SquareMatrix<float, 12> F; // 离散状态转移矩阵
	F.setIdentity();

	for (uint8_t i = 0; i < 3; i++) {
		F(i, i + 3) = dt; // position 对 velocity 的导数

		for (uint8_t j = 0; j < 3; j++) {
			// position/velocity 对加速度零偏的导数；零偏在 body/IMU 系，需经 R_imu_to_world 转世界系
			F(i, j + 6) = -0.5f * dt * dt * R_imu_to_world(i, j);
			F(i + 3, j + 6) = -dt * R_imu_to_world(i, j);
		}
	}

	matrix::Matrix<float, 12, 3> G_acc; // 加速度白噪声到状态噪声的输入矩阵
	G_acc.zero();

	for (uint8_t i = 0; i < 3; i++) {
		for (uint8_t j = 0; j < 3; j++) {
			G_acc(i, j) = 0.5f * dt * dt * R_imu_to_world(i, j);
			G_acc(i + 3, j) = dt * R_imu_to_world(i, j);
		}
	}

	matrix::SquareMatrix<float, 12> Q; // 离散过程噪声协方差
	Q.zero();

	const float sigma_acc = math::max(params.sigma_acc,
					  0.001f); // 防止噪声被调成 0 后协方差失去可观测余量
	Q += (sigma_acc * sigma_acc) * (G_acc * G_acc.T());

	const float sigma_bias = math::max(params.sigma_acc_bias_rw, 0.0001f);
	const float bias_q = sigma_bias * sigma_bias * dt; // 零偏随机游走离散方差增量
	Q(6, 6) += bias_q;
	Q(7, 7) += bias_q;
	Q(8, 8) += bias_q;

	const float sigma_lever = math::max(params.sigma_lever_rw, 0.0f);
	const float lever_q = sigma_lever * sigma_lever * dt; // 杆臂随机游走离散方差增量，通常为 0
	Q(9, 9) += lever_q;
	Q(10, 10) += lever_q;
	Q(11, 11) += lever_q;

	_P = F * _P * F.T() + Q;
	symmetrize(_P);
	exportState();

	return true;
}

/**
 * @brief 使用三维动捕刚体位置观测执行 Kalman 校正。
 *
 * @param position 世界系下的动捕刚体原点位置 p_WR，单位 m。
 * @param R_rigid_to_world 动捕刚体系 R 到世界系 W 的旋转矩阵。
 * @param params 位置测量噪声和创新门限参数。
 * @return true 表示校正完成；false 表示观测无效、矩阵不可逆或被卡方门限拒绝。
 *
 * @usage 观测模型为 p_WR = p_WI - R_WR * r_RI_R。
 */
bool Kalman::correctMocapPosition(const matrix::Vector3f &position, const matrix::Dcmf &R_rigid_to_world,
				  const Params &params)
{
	if (!_initialized || !vectorFinite(position)) {
		return false;
	}

	const matrix::Vector3f imu_position(_x(0), _x(1), _x(2)); // 当前 IMU 原点位置估计 p_WI，单位 m
	const matrix::Vector3f lever_arm(_x(9), _x(10), _x(11));  // 当前杆臂估计 r_RI_R，单位 m
	const matrix::Vector3f predicted_position = imu_position - R_rigid_to_world * lever_arm; // h(x)

	matrix::Matrix<float, 3, 12> H; // 动捕位置观测矩阵：H = [I, 0, 0, -R_WR]
	H.zero();
	H(0, 0) = 1.f;
	H(1, 1) = 1.f;
	H(2, 2) = 1.f;

	for (uint8_t i = 0; i < 3; i++) {
		for (uint8_t j = 0; j < 3; j++) {
			H(i, j + 9) = -R_rigid_to_world(i, j); // 观测对杆臂 r_RI_R 的偏导
		}
	}

	matrix::SquareMatrix<float, 3> R_meas; // 位置测量噪声协方差
	R_meas.zero();
	const float sigma_pos = math::max(params.sigma_position, 0.0001f);
	const float meas_var = sigma_pos * sigma_pos;
	R_meas(0, 0) = meas_var;
	R_meas(1, 1) = meas_var;
	R_meas(2, 2) = meas_var;

	const matrix::Vector3f innovation = position - predicted_position; // z - h(x)
	const matrix::SquareMatrix<float, 3> S = H * _P * H.T() + R_meas; // 创新协方差
	matrix::SquareMatrix<float, 3> S_inv;                            // 创新协方差逆矩阵

	if (!matrix::inv(S, S_inv)) {
		return false;
	}

	const matrix::Vector3f normalized_innovation = S_inv * innovation; // S^-1 * innovation
	const float chi2 = innovation.dot(normalized_innovation);          // innovation^T * S^-1 * innovation
	_last_position_innovation = innovation;
	_last_position_chi2 = chi2;

	if (params.use_position_gate && (chi2 > math::max(params.position_gate_chi2, 1.f))) {
		return false;
	}

	const matrix::Matrix<float, 12, 3> K = _P * H.T() * S_inv; // Kalman 增益
	_x += K * innovation;

	matrix::SquareMatrix<float, 12> I; // 12 维单位矩阵
	I.setIdentity();
	const matrix::SquareMatrix<float, 12> I_KH = I - K * H; // Joseph 形式中的 (I - KH)
	_P = I_KH * _P * I_KH.T() + K * R_meas * K.T();
	symmetrize(_P);
	exportState();

	return true;
}

/**
 * @brief 使用三维 IMU 原点位置观测执行 Kalman 校正。
 *
 * @param position 世界系下的 IMU 原点位置 p_WI，单位 m。
 * @param params 位置测量噪声和创新门限参数。
 * @return true 表示校正完成；false 表示观测无效、矩阵不可逆或被卡方门限拒绝。
 *
 * @usage 兼容旧调用。完整动捕融合应使用 correctMocapPosition()，否则杆臂状态不可观。
 */
bool Kalman::correctPosition(const matrix::Vector3f &position, const Params &params)
{
	if (!_initialized || !vectorFinite(position)) {
		return false;
	}

	matrix::Matrix<float, 3, 12> H; // IMU 原点位置观测矩阵：H = [I, 0, 0, 0]
	H.zero();
	H(0, 0) = 1.f;
	H(1, 1) = 1.f;
	H(2, 2) = 1.f;

	matrix::SquareMatrix<float, 3> R_meas;
	R_meas.zero();
	const float sigma_pos = math::max(params.sigma_position, 0.0001f);
	const float meas_var = sigma_pos * sigma_pos;
	R_meas(0, 0) = meas_var;
	R_meas(1, 1) = meas_var;
	R_meas(2, 2) = meas_var;

	const matrix::Vector3f innovation(position(0) - _x(0), position(1) - _x(1), position(2) - _x(2));
	const matrix::SquareMatrix<float, 3> S = H * _P * H.T() + R_meas;
	matrix::SquareMatrix<float, 3> S_inv;

	if (!matrix::inv(S, S_inv)) {
		return false;
	}

	const matrix::Vector3f normalized_innovation = S_inv * innovation;
	const float chi2 = innovation.dot(normalized_innovation);
	_last_position_innovation = innovation;
	_last_position_chi2 = chi2;

	if (params.use_position_gate && (chi2 > math::max(params.position_gate_chi2, 1.f))) {
		return false;
	}

	const matrix::Matrix<float, 12, 3> K = _P * H.T() * S_inv;
	_x += K * innovation;

	matrix::SquareMatrix<float, 12> I;
	I.setIdentity();
	const matrix::SquareMatrix<float, 12> I_KH = I - K * H;
	_P = I_KH * _P * I_KH.T() + K * R_meas * K.T();
	symmetrize(_P);
	exportState();

	return true;
}

/**
 * @brief 将状态向量中的位置、速度和零偏同步到便捷缓存。
 *
 * @usage reset()/predict()/correctPosition() 成功改变状态后调用。
 */
void Kalman::exportState()
{
	_position(0) = _x(0);
	_position(1) = _x(1);
	_position(2) = _x(2);
	_velocity(0) = _x(3);
	_velocity(1) = _x(4);
	_velocity(2) = _x(5);
	_accel_bias(0) = _x(6);
	_accel_bias(1) = _x(7);
	_accel_bias(2) = _x(8);
	_lever_arm(0) = _x(9);
	_lever_arm(1) = _x(10);
	_lever_arm(2) = _x(11);
}

/**
 * @brief 强制 12x12 矩阵保持对称。
 *
 * @param[in,out] m 需要对称化的协方差矩阵。
 *
 * @usage 预测和 Joseph 校正后调用，消除浮点运算带来的微小非对称误差。
 */
void Kalman::symmetrize(matrix::SquareMatrix<float, 12> &m)
{
	for (uint8_t i = 0; i < 12; i++) {
		for (uint8_t j = i + 1; j < 12; j++) {
			const float average = 0.5f * (m(i, j) + m(j, i)); // 上下三角对应元素平均值
			m(i, j) = average;
			m(j, i) = average;
		}
	}
}

/**
 * @brief 检查三维向量所有元素是否有限。
 *
 * @param v 待检查向量。
 * @return true 表示三个元素均为 finite；false 表示存在 NaN 或 Inf。
 *
 * @usage 传感器输入、重力向量等进入滤波计算前做轻量保护。
 */
bool Kalman::vectorFinite(const matrix::Vector3f &v)
{
	return PX4_ISFINITE(v(0)) && PX4_ISFINITE(v(1)) && PX4_ISFINITE(v(2));
}
