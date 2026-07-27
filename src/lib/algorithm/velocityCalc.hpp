/*
 * @Date: 2025-06-16 17:00:28
 * @LastEditTime: 2025-06-18 11:10:20
 * @LastEditors: wangwenshuai
 * @description:
 */
#pragma once

#include <drivers/drv_hrt.h>
#include <lib/algorithm/Kalman.hpp>
#include <matrix/math.hpp>

#include <math.h>
#include <stdint.h>
#include <stdio.h>

#define D2R(angle) ((angle) * M_PI / (double)180.0f)

#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif

class VelocityCalc
{
public:
	enum class Method : uint8_t {
		SlidingWindow = 0, ///< 滑动窗口线性回归，对位置直接求速度
		Kalman = 1,        ///< IMU 预测 + 动捕/位置观测校正的 12 维卡尔曼滤波
	};

	struct KalmanParams {
		matrix::Vector3f gravity{0.f, 0.f, 9.80665f}; ///< 世界系重力加速度，单位 m/s^2；debug_vect 为 NED/z-down 时 z 为正
		float sigma_acc{1.5f};                        ///< 加速度测量/模型误差标准差，单位 m/s^2
		float sigma_acc_bias_rw{0.02f};               ///< 加速度计零偏随机游走标准差，单位 m/s^2/sqrt(s)
		float sigma_lever_rw{0.0f};                   ///< 杆臂随机游走标准差，单位 m/sqrt(s)，通常设为 0
		float sigma_mocap_pos{0.002f};                ///< debug_vect/动捕位置测量标准差，单位 m
		matrix::Vector3f lever_arm_RI_R{0.f, 0.f, 0.f}; ///< 从动捕刚体原点 R 指向 IMU 原点 I 的杆臂，R 系，单位 m
		float init_pos_std{0.005f};                   ///< 初始位置标准差，单位 m
		float init_vel_std{1.0f};                     ///< 初始速度标准差，单位 m/s
		float init_bias_std{0.5f};                    ///< 初始加速度计零偏标准差，单位 m/s^2
		float init_lever_std{0.05f};                  ///< 初始杆臂标准差，单位 m；杆臂不确定时适当调大
		float max_predict_dt{0.01f};                  ///< 单次 IMU 预测最大步长，单位 s；更大 dt 会拆分积分
		float mocap_gate_chi2{16.27f};                ///< 三维位置创新卡方门限，用于剔除动捕/视觉跳点
		bool use_mocap_gate{true};                    ///< 是否启用位置观测创新门限
	};

	struct Params {
		Method method{Method::SlidingWindow}; ///< 当前速度计算方法
		uint8_t sliding_window{10};           ///< 滑动窗口样本数，范围 2..100
		float outlier_min_gate{0.15f};        ///< 滑窗位置跳变剔除最小门限，单位 m
		KalmanParams kalman{};               ///< 卡尔曼滤波参数集合
	};

	/**
	 * @brief 构造速度估计器，内部状态保持默认未初始化状态。
	 *
	 * @usage 创建对象后直接调用 `update()`；Kalman 模式会在第一帧有效位置时初始化。
	 */
	VelocityCalc() = default;

	/**
	 * @brief 析构速度估计器。
	 *
	 * @usage 类内不持有动态资源，默认析构即可。
	 */
	~VelocityCalc() = default;

	/**
	 * @brief 旧一维接口：用当前系统时间从一维位置计算速度。
	 *
	 * @param times 滑窗样本数。
	 * @param position 一维位置样本，单位 m。
	 * @return 1 表示 `_vel` 有效；0 表示暂不可用。
	 */
	uint8_t OneDimesionCalc(uint8_t times, float position);

	/**
	 * @brief 旧一维接口：用指定采样时间从一维位置计算速度。
	 *
	 * @param times 滑窗样本数。
	 * @param position 一维位置样本，单位 m。
	 * @param timestamp 采样时间戳，单位 us。
	 * @return 1 表示 `_vel` 有效；0 表示暂不可用。
	 */
	uint8_t OneDimesionCalc(uint8_t times, float position, hrt_abstime timestamp);

	/**
	 * @brief 旧一维接口：用指定采样时间和跳点门限从一维位置计算速度。
	 *
	 * @param times 滑窗样本数。
	 * @param position 一维位置样本，单位 m。
	 * @param timestamp 采样时间戳，单位 us。
	 * @param outlier_min_gate 跳点剔除最小门限，单位 m。
	 * @return 1 表示 `_vel` 有效；0 表示暂不可用。
	 */
	uint8_t OneDimesionCalc(uint8_t times, float position, hrt_abstime timestamp, float outlier_min_gate);

	/**
	 * @brief 重置滑窗和 Kalman 的所有状态。
	 *
	 * @usage 外部发现传感器流中断、坐标系重置或需要重新开始估计时调用。
	 */
	void reset();

	/**
	 * @brief 用指定位置/速度/零偏重置 Kalman 状态。
	 *
	 * @param timestamp 状态时间戳，单位 us。
	 * @param position 世界系动捕刚体原点位置 p_WR，单位 m。
	 * @param velocity 世界系速度，单位 m/s。
	 * @param accel_bias body FRD 加速度零偏，单位 m/s^2。
	 */
	void resetKalman(hrt_abstime timestamp, const matrix::Vector3f &position,
			 const matrix::Vector3f &velocity = matrix::Vector3f{},
			 const matrix::Vector3f &accel_bias = matrix::Vector3f{});

	/**
	 * @brief 更新估计器参数并做安全限幅。
	 *
	 * @param params 外部参数集合。
	 */
	void setParams(const Params &params);

	/**
	 * @brief 仅使用位置更新速度估计器。
	 *
	 * @param position 世界系位置，单位 m。
	 * @param timestamp 采样时间戳，单位 us。
	 * @param params 速度估计参数。
	 * @return true 表示速度输出有效。
	 */
	bool update(const matrix::Vector3f &position, hrt_abstime timestamp, const Params &params);

	/**
	 * @brief 使用位置、加速度和姿态更新速度估计器。
	 *
	 * @param position 世界系位置，单位 m。
	 * @param timestamp 采样时间戳，单位 us。
	 * @param accel_body body FRD 加速度，单位 m/s^2。
	 * @param q_nb body 到世界系姿态四元数。
	 * @param params 速度估计参数。
	 * @return true 表示速度输出有效。
	 */
	bool update(const matrix::Vector3f &position, hrt_abstime timestamp,
		    const matrix::Vector3f &accel_body, const matrix::Quatf &q_nb, const Params &params);

	/**
	 * @brief 仅执行 IMU 状态预测（不做位置修正）。
	 *
	 * @param timestamp 预测时刻时间戳，单位 us。
	 * @param accel_body 当前 IMU body FRD 加速度，包含重力，单位 m/s^2。
	 * @param q_nb 当前 body 到世界系姿态四元数。
	 * @param params 用于预测的速度估计参数。
	 * @return true 表示本次预测已执行且状态推进成功。
	 */
	bool predict(hrt_abstime timestamp, const matrix::Vector3f &accel_body, const matrix::Quatf &q_nb,
		     const Params &params);

	/**
	 * @brief 仅执行位置修正（不做 IMU 预测）。
	 *
	 * @param timestamp 修正时刻时间戳，单位 us。
	 * @param position 世界系位置观测，单位 m。
	 * @param q_nb 可选 body 到世界系姿态四元数（用于启用动捕杆臂观测模型）。
	 * @param params 用于修正与协方差更新的速度估计参数。
	 * @return true 表示修正完成并可用于速度输出；
	 *         false 表示未初始化、时间不一致、观测无效或被门限拒绝。
	 */
	bool correct(hrt_abstime timestamp, const matrix::Vector3f &position, const matrix::Quatf *q_nb, const Params &params);

	/**
	 * @brief 查询 Kalman 是否已完成位置初始化。
	 *
	 * @return true 表示已经拿到第一帧可用于 Kalman 的位置并建立状态。
	 */
	bool kalmanInitialized() const { return _kf_initialized; }

	/**
	 * @brief 返回当前速度计算方法。
	 *
	 * @return 当前 `Method` 枚举值。
	 */
	Method method() const { return _params.method; }

	/**
	 * @brief 返回最近一次三维速度估计。
	 *
	 * @return 世界系速度引用，单位 m/s。
	 */
	const matrix::Vector3f &velocity() const { return _velocity; }

	/**
	 * @brief 返回最近一次位置估计。
	 *
	 * @return 世界系位置引用，单位 m。
	 */
	const matrix::Vector3f &position() const { return _position; }

	/**
	 * @brief 返回 Kalman 当前估计的加速度计零偏。
	 *
	 * @return body FRD 加速度零偏引用，单位 m/s^2。
	 */
	const matrix::Vector3f &accelBias() const { return _accel_bias; }

	/**
	 * @brief 查询 Kalman 是否已初始化。
	 *
	 * @return true 表示 Kalman 已经用第一帧位置初始化；滑窗模式可忽略该状态。
	 */
	bool initialized() const { return _kf_initialized; }

	float _vel{};  ///< 计算得到的一维速度，保留旧接口兼容性

private:
	bool fitLine(uint8_t count, double &slope, double &intercept, double &rms) const;
	bool isOutlier(float position, hrt_abstime timestamp, float outlier_min_gate) const;

	bool updateSlidingWindow3D(const matrix::Vector3f &position, hrt_abstime timestamp, const Params &params);
	bool updateKalman(const matrix::Vector3f &position, hrt_abstime timestamp,
			  const matrix::Vector3f *accel_body, const matrix::Quatf *q_nb, const Params &params);
	bool predictKalman(hrt_abstime timestamp, const matrix::Vector3f &accel_body, const matrix::Quatf &q_nb);
	void predictKalmanStep(float dt, const matrix::Vector3f &accel_body, const matrix::Dcmf &R_nb);
	bool correctKalmanPosition(const matrix::Vector3f &position, const matrix::Dcmf *R_rigid_to_world);
	void applyKalmanParams(const KalmanParams &params);
	void resetAxis(uint8_t axis);
	bool axisOneDimensionCalc(uint8_t axis, uint8_t times, float position, hrt_abstime timestamp, float outlier_min_gate);
	bool axisFitLine(uint8_t axis, uint8_t count, double &slope, double &intercept, double &rms) const;
	bool axisIsOutlier(uint8_t axis, float position, hrt_abstime timestamp, float outlier_min_gate) const;
	static bool vectorFinite(const matrix::Vector3f &v);
	Kalman::Params kalmanCoreParams() const;

	float _pos[100] {};                         ///< 旧一维接口的位置环形缓冲，单位 m
	hrt_abstime _time[100] {};                  ///< 旧一维接口的位置采样时间戳，单位 us
	uint8_t _window{0};                         ///< 旧一维接口当前窗口长度
	uint8_t _sample_count{0};                   ///< 旧一维接口当前有效样本数
	uint8_t _index{0};                          ///< 旧一维接口下一个写入位置
	uint8_t _consecutive_rejects{0};            ///< 旧一维接口连续跳点拒绝次数
	hrt_abstime _last_time{0};                  ///< 旧一维接口上一帧时间戳，单位 us

	float _pos3[3][100] {};                     ///< 三轴滑窗位置环形缓冲，[axis][sample]，单位 m
	hrt_abstime _time3[3][100] {};              ///< 三轴滑窗位置采样时间戳，[axis][sample]，单位 us
	uint8_t _window3[3] {};                     ///< 三轴滑窗每个轴的窗口长度
	uint8_t _sample_count3[3] {};               ///< 三轴滑窗每个轴的有效样本数
	uint8_t _index3[3] {};                      ///< 三轴滑窗每个轴的下一个写入位置
	uint8_t _consecutive_rejects3[3] {};        ///< 三轴滑窗每个轴的连续跳点拒绝次数
	hrt_abstime _last_time3[3] {};              ///< 三轴滑窗每个轴的上一帧时间戳，单位 us
	float _axis_velocity[3] {};                 ///< 三轴滑窗拟合得到的世界系速度，单位 m/s

	Params _params{};                           ///< 当前生效的速度估计参数
	Kalman _kalman{};                           ///< 通用 12 维 Kalman 滤波核心，负责预测、校正、杆臂估计和协方差维护
	matrix::Vector3f _position{};               ///< 最近一次输出的 IMU 原点位置估计，世界系，单位 m
	matrix::Vector3f _velocity{};               ///< 最近一次输出的速度估计，世界系，单位 m/s
	matrix::Vector3f _accel_bias{};             ///< 卡尔曼估计的加速度计零偏，body FRD，单位 m/s^2
	hrt_abstime _kf_time{0};                    ///< 卡尔曼状态时间戳，单位 us
	bool _kf_initialized{false};                ///< 卡尔曼滤波器是否已经用第一帧位置初始化
	bool _have_last_imu{false};                 ///< 是否缓存了可用于补预测的上一帧 IMU 输入
	matrix::Vector3f _last_accel_body{};        ///< 最近一次 body FRD 加速度测量，包含重力，单位 m/s^2
	matrix::Quatf _last_q_nb{};                 ///< 最近一次 body 到世界系的姿态四元数 q_nb

	static constexpr float MAX_SAMPLE_INTERVAL{0.5f};             ///< 滑窗允许的最大相邻采样间隔，单位 s
	static constexpr float DEFAULT_OUTLIER_MIN_GATE{0.15f};       ///< 默认位置跳变剔除最小门限，单位 m
	static constexpr float OUTLIER_SIGMA_GATE{6.0f};              ///< 滑窗残差 RMS 的倍数门限
	static constexpr uint8_t MIN_OUTLIER_SAMPLES{4};              ///< 开始做跳点检测前需要的最少样本数
	static constexpr uint8_t MAX_CONSECUTIVE_REJECTS{3};          ///< 连续拒绝达到该次数后重置滑窗
	static constexpr float OUT_OF_SEQUENCE_TOLERANCE_US{100.0f};  ///< 卡尔曼允许的轻微乱序时间容差，单位 us
};

using FIRST_DERIVATIVE = VelocityCalc;
