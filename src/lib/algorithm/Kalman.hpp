/*
 * @Date: 2026-06-22
 * @description: Generic IMU + mocap-position Kalman filter with lever-arm state.
 */
#pragma once

#include <matrix/math.hpp>

#include <stdint.h>

/**
 * @brief 通用 12 维 IMU + 动捕位置 Kalman 滤波器。
 *
 * 状态固定为：
 *   x = [p_WI, v_WI, b_a_I, r_RI_R]^T
 *
 * 其中：
 * - p_WI：IMU 原点 I 在世界系 W 下的位置，单位 m；
 * - v_WI：IMU 原点 I 在世界系 W 下的速度，单位 m/s；
 * - b_a_I：加速度计零偏，表达在 IMU/body 系，单位 m/s^2；
 * - r_RI_R：从动捕刚体原点 R 指向 IMU 原点 I 的杆臂，表达在刚体系 R，单位 m。
 *
 * 观测模型固定为教程中的形式：
 *   p_WR = p_WI - R_WR * r_RI_R
 *
 * @usage
 * 1. 调用 reset() 用第一帧动捕位置/姿态初始化状态；
 * 2. 每帧 IMU 调用 predict() 做高频预测；
 * 3. 每帧动捕位置调用 correctMocapPosition() 做低频校正；
 * 4. 通过 position() / velocity() / accelBias() / leverArm() 读取当前估计。
 */
class Kalman
{
public:
	/**
	 * @brief Kalman 噪声、初值和门限参数。
	 *
	 * @usage 调用方可每次 predict/correct 前传入最新参数；本类内部不会读取 PX4 参数系统。
	 */
	struct Params {
		matrix::Vector3f gravity{0.f, 0.f, 9.80665f}; ///< 世界系重力向量，单位 m/s^2；NED/z-down 通常为 +9.80665
		float sigma_acc{1.5f};                        ///< 加速度测量/模型等效噪声标准差，单位 m/s^2
		float sigma_acc_bias_rw{0.02f};               ///< 加速度零偏随机游走标准差，单位 m/s^2/sqrt(s)
		float sigma_lever_rw{0.0f};                   ///< 杆臂随机游走标准差，单位 m/sqrt(s)，通常设为 0
		float sigma_position{0.002f};                 ///< 三维位置测量单轴标准差，单位 m
		float init_pos_std{0.005f};                   ///< 初始位置标准差，单位 m
		float init_vel_std{1.0f};                     ///< 初始速度标准差，单位 m/s
		float init_bias_std{0.5f};                    ///< 初始加速度零偏标准差，单位 m/s^2
		float init_lever_std{0.05f};                  ///< 初始杆臂标准差，单位 m；杆臂不确定时应适当调大
		matrix::Vector3f lever_arm_RI_R{0.f, 0.f, 0.f}; ///< 杆臂初值：从 R 原点指向 I 原点，表达在 R 系，单位 m
		float position_gate_chi2{16.27f};             ///< 三维位置创新卡方门限；16.27 约等于 99.9%
		bool use_position_gate{true};                 ///< true 时启用位置观测创新卡方剔除
	};

	/**
	 * @brief 构造未初始化滤波器。
	 *
	 * @usage 构造后必须先调用 reset()，否则 predict()/correctPosition() 会返回 false。
	 */
	Kalman() = default;

	/**
	 * @brief 重置滤波器为未初始化状态，并清空状态、协方差和诊断量。
	 *
	 * @usage 传感器时间倒退、坐标系重置、输入非法或外部需要重新开始估计时调用。
	 */
	void reset();

	/**
	 * @brief 用指定状态初始化滤波器。
	 *
	 * @param position 初始世界系位置，单位 m。
	 * @param R_rigid_to_world 动捕刚体系 R 到世界系 W 的旋转矩阵。
	 * @param velocity 初始世界系速度，单位 m/s。
	 * @param accel_bias 初始 IMU/body 系加速度零偏，单位 m/s^2。
	 * @param params 初始协方差参数。
	 *
	 * @usage 第一帧可靠动捕位姿到来时调用；若没有速度和零偏先验，可传零向量。
	 */
	void reset(const matrix::Vector3f &position, const matrix::Dcmf &R_rigid_to_world, const matrix::Vector3f &velocity,
		   const matrix::Vector3f &accel_bias, const Params &params);

	/**
	 * @brief 根据 IMU 加速度执行一次离散预测。
	 *
	 * @param dt 预测步长，单位 s，必须为正且有限。
	 * @param accel_body IMU/body 系加速度计读数，包含重力，单位 m/s^2。
	 * @param R_imu_to_world IMU/body 到世界系的旋转矩阵。
	 * @param params 过程噪声和重力参数。
	 * @return true 表示预测成功；false 表示滤波器未初始化或输入非法。
	 *
	 * @usage 高频 IMU 数据到来时调用；调用方应在外层限制或拆分过大的 dt。
	 */
	bool predict(float dt, const matrix::Vector3f &accel_body, const matrix::Dcmf &R_imu_to_world,
		     const Params &params);

	/**
	 * @brief 用三维动捕刚体位置观测校正状态。
	 *
	 * @param position 世界系下的动捕刚体原点位置 p_WR，单位 m。
	 * @param R_rigid_to_world 动捕刚体系 R 到世界系 W 的旋转矩阵。
	 * @param params 位置测量噪声和门限参数。
	 * @return true 表示校正成功；false 表示未初始化、输入非法、创新协方差不可逆或被门限拒绝。
	 *
	 * @usage 动捕/视觉位置到来时调用；输出速度来自校正后的 IMU 原点状态。
	 */
	bool correctMocapPosition(const matrix::Vector3f &position, const matrix::Dcmf &R_rigid_to_world,
				  const Params &params);

	/**
	 * @brief 用三维 IMU 原点位置观测校正状态。
	 *
	 * @param position 世界系下的 IMU 原点位置 p_WI，单位 m。
	 * @param params 位置测量噪声和门限参数。
	 * @return true 表示校正成功；false 表示未初始化、输入非法、创新协方差不可逆或被门限拒绝。
	 *
	 * @usage 兼容没有动捕刚体姿态/杆臂的旧调用；完整动捕融合应优先使用 correctMocapPosition()。
	 */
	bool correctPosition(const matrix::Vector3f &position, const Params &params);

	/**
	 * @brief 查询滤波器是否已经初始化。
	 *
	 * @return true 表示已调用 reset(position, velocity, bias, params) 完成初始化。
	 */
	bool initialized() const { return _initialized; }

	/**
	 * @brief 返回当前世界系位置估计。
	 *
	 * @return IMU 原点位置 p_WI，单位 m。
	 */
	const matrix::Vector3f &position() const { return _position; }

	/**
	 * @brief 返回当前世界系速度估计。
	 *
	 * @return 速度向量引用，单位 m/s。
	 */
	const matrix::Vector3f &velocity() const { return _velocity; }

	/**
	 * @brief 返回当前 IMU/body 系加速度零偏估计。
	 *
	 * @return 零偏向量引用，单位 m/s^2。
	 */
	const matrix::Vector3f &accelBias() const { return _accel_bias; }

	/**
	 * @brief 返回当前杆臂估计。
	 *
	 * @return 从动捕刚体原点 R 指向 IMU 原点 I 的杆臂，表达在 R 系，单位 m。
	 */
	const matrix::Vector3f &leverArm() const { return _lever_arm; }

	/**
	 * @brief 返回当前 12 维状态协方差。
	 *
	 * @return 协方差矩阵引用；状态顺序为 [p_WI, v_WI, b_a_I, r_RI_R]。
	 */
	const matrix::SquareMatrix<float, 12> &covariance() const { return _P; }

	/**
	 * @brief 返回最近一次位置校正创新。
	 *
	 * @return 创新 z-Hx，单位 m；可用于调试坐标系、时间同步和测量噪声。
	 */
	const matrix::Vector3f &lastPositionInnovation() const { return _last_position_innovation; }

	/**
	 * @brief 返回最近一次位置校正卡方距离。
	 *
	 * @return innovation^T S^-1 innovation；未校正前默认为 0。
	 */
	float lastPositionChi2() const { return _last_position_chi2; }

private:
	static void symmetrize(matrix::SquareMatrix<float, 12> &m);
	static bool vectorFinite(const matrix::Vector3f &v);
	void exportState();

	matrix::Vector<float, 12> _x{};                 ///< 12 维状态：[p_WI, v_WI, b_a_I, r_RI_R]
	matrix::SquareMatrix<float, 12> _P{};           ///< 12 维状态协方差矩阵
	matrix::Vector3f _position{};                   ///< 缓存的 IMU 原点世界系位置 p_WI，单位 m
	matrix::Vector3f _velocity{};                   ///< 缓存的世界系速度估计，单位 m/s
	matrix::Vector3f _accel_bias{};                 ///< 缓存的 body/IMU 系加速度零偏，单位 m/s^2
	matrix::Vector3f _lever_arm{};                  ///< 缓存的杆臂 r_RI_R，单位 m
	matrix::Vector3f _last_position_innovation{};   ///< 最近一次位置观测创新，单位 m
	float _last_position_chi2{0.f};                 ///< 最近一次位置观测卡方距离
	bool _initialized{false};                       ///< 是否已经完成状态初始化
};
