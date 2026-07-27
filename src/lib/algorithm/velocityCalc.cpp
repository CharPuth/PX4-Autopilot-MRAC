/*
 * @Date: 2025-06-16 17:00:21
 * @LastEditTime: 2025-06-18 21:31:24
 * @LastEditors: wangwenshuai
 * @description:
 */
#include "velocityCalc.hpp"

#include <lib/mathlib/mathlib.h>

/**
 * @brief 使用当前系统时间计算一维位置的一阶导数。
 *
 * @param times 滑动窗口样本数，合法范围 2..100。
 * @param position 当前一维位置样本，单位 m。
 * @return 1 表示窗口已填满并成功输出速度；0 表示样本不足、输入非法或被跳点拒绝。
 *
 * @usage 兼容旧 FIRST_DERIVATIVE 接口；调用成功后从 `_vel` 读取速度。
 */
uint8_t VelocityCalc::OneDimesionCalc(uint8_t times, float position)
{
	return OneDimesionCalc(times, position, hrt_absolute_time());
}

/**
 * @brief 使用外部采样时间戳计算一维位置的一阶导数。
 *
 * @param times 滑动窗口样本数，合法范围 2..100。
 * @param position 当前一维位置样本，单位 m。
 * @param timestamp 当前样本采集时间戳，单位 us；传 0 时内部改用 `hrt_absolute_time()`。
 * @return 1 表示速度有效；0 表示速度暂不可用。
 *
 * @usage 推荐在传感器消息带 timestamp 时调用该重载，避免用到达时间代替采样时间。
 */
uint8_t VelocityCalc::OneDimesionCalc(uint8_t times, float position, hrt_abstime timestamp)
{
	return OneDimesionCalc(times, position, timestamp, DEFAULT_OUTLIER_MIN_GATE);
}

/**
 * @brief 使用滑动窗口线性回归计算一维速度，并按位置残差剔除跳点。
 *
 * @param times 滑动窗口样本数，合法范围 2..100。
 * @param position 当前一维位置样本，单位 m。
 * @param timestamp 当前样本采集时间戳，单位 us；传 0 时内部改用 `hrt_absolute_time()`。
 * @param outlier_min_gate 跳点剔除最小门限，单位 m。
 * @return 1 表示线性回归速度已经写入 `_vel`；0 表示未输出新速度。
 *
 * @usage 该函数保留给已有一维调用点；三维速度估计优先使用 `update()`。
 */
uint8_t VelocityCalc::OneDimesionCalc(uint8_t times, float position, hrt_abstime timestamp, float outlier_min_gate)
{
	if ((times < 2) || (times > 100) || !PX4_ISFINITE(position)) {
		reset();
		return 0;
	}

	const hrt_abstime now = (timestamp != 0) ? timestamp :
				hrt_absolute_time(); // 当前样本时间戳，优先使用外部传入采样时刻

	if (_window != times) {
		reset();
		_window = times;
	}

	if (_sample_count > 0) {
		const float dt = (now - _last_time) * 1e-6f; // 与上一帧的采样间隔，单位 s

		if ((now <= _last_time) || (dt > MAX_SAMPLE_INTERVAL)) {
			reset();
			_window = times;
		}
	}

	if (isOutlier(position, now, outlier_min_gate)) {
		_consecutive_rejects++;

		if (_consecutive_rejects >= MAX_CONSECUTIVE_REJECTS) {
			reset();
			_window = times;
		}

		return 0;
	}

	_pos[_index] = position;
	_time[_index] = now;
	_last_time = now;
	_index = (_index + 1) % _window;
	_consecutive_rejects = 0;

	if (_sample_count < _window) {
		_sample_count++;
	}

	if (_sample_count < _window) {
		return 0;
	}

	double slope = 0.0;     // 线性拟合斜率，即位置一阶导数/速度，单位 m/s
	double intercept = 0.0; // 线性拟合截距，单位 m
	double rms = 0.0;       // 线性拟合残差 RMS，单位 m，用于判断拟合质量

	if (!fitLine(_sample_count, slope, intercept, rms)) {
		return 0;
	}

	_vel = static_cast<float>(slope);
	return 1;
}

/**
 * @brief 重置滑动窗口和卡尔曼滤波器的全部内部状态。
 *
 * @usage 输入时间倒退、位置非法或外部希望重新初始化速度估计器时调用。
 */
void VelocityCalc::reset()
{
	_vel = 0.0f;
	_window = 0;
	_sample_count = 0;
	_index = 0;
	_consecutive_rejects = 0;
	_last_time = 0;
	_position.zero();
	_velocity.zero();
	_accel_bias.zero();
	_kf_initialized = false;
	_kf_time = 0;
	_have_last_imu = false;
	_last_accel_body.zero();
	_last_q_nb = matrix::Quatf();
	_kalman.reset();

	for (uint8_t axis = 0; axis < 3; axis++) {
		resetAxis(axis);
	}
}

/**
 * @brief 用一帧动捕刚体位置初始化或重置 12 维卡尔曼状态。
 *
 * @param timestamp 初始化时刻，单位 us。
 * @param position 初始世界系动捕刚体原点位置 p_WR，单位 m。
 * @param velocity 初始世界系速度，单位 m/s；默认 0。
 * @param accel_bias 初始 body FRD 加速度计零偏，单位 m/s^2；默认 0。
 *
 * @usage 第一帧位置到来或滤波器需要重新对齐时调用；若调用点没有姿态，使用单位 R_WR 初始化。
 */
void VelocityCalc::resetKalman(hrt_abstime timestamp, const matrix::Vector3f &position,
			       const matrix::Vector3f &velocity, const matrix::Vector3f &accel_bias)
{
	matrix::Dcmf
	R_identity; // 无姿态输入的旧接口使用 R_WR = I；完整动捕融合路径会在 updateKalman() 中用真实姿态初始化
	R_identity.setIdentity();
	_kalman.reset(position, R_identity, velocity, accel_bias, kalmanCoreParams());

	_position = _kalman.position();
	_velocity = _kalman.velocity();
	_accel_bias = _kalman.accelBias();
	_kf_time = timestamp;
	_kf_initialized = true;
	_have_last_imu = false;
}

/**
 * @brief 写入并限幅当前速度估计参数。
 *
 * @param params 外部传入的速度估计配置，通常来自 QGC 参数缓存。
 *
 * @usage 每次 `update()` 前都会调用，用于支持飞行中调参。
 */
void VelocityCalc::setParams(const Params &params)
{
	_params = params;
	_params.sliding_window = math::constrain(params.sliding_window, static_cast<uint8_t>(2), static_cast<uint8_t>(100));
	_params.outlier_min_gate = (PX4_ISFINITE(params.outlier_min_gate) && (params.outlier_min_gate > 0.f)) ?
				   params.outlier_min_gate : DEFAULT_OUTLIER_MIN_GATE;
	applyKalmanParams(params.kalman);
}

/**
 * @brief 更新三维位置速度估计，不带 IMU 预测输入。
 *
 * @param position 当前世界系位置测量，单位 m。
 * @param timestamp 当前位置采样时间戳，单位 us。
 * @param params 速度估计参数；`method` 为 SlidingWindow 时直接三轴滑窗，Kalman 时只做位置初始化/校正。
 * @return true 表示 `velocity()` 输出有效；false 表示样本不足、初始化中或观测被拒绝。
 *
 * @usage 适用于只有位置输入的调用点；如果选择 Kalman 且有 IMU，应使用带 `accel_body/q_nb` 的重载。
 */
bool VelocityCalc::update(const matrix::Vector3f &position, hrt_abstime timestamp, const Params &params)
{
	setParams(params);

	if (!vectorFinite(position)) {
		reset();
		return false;
	}

	if (_params.method == Method::Kalman) {
		return updateKalman(position, timestamp, nullptr, nullptr, _params);
	}

	return updateSlidingWindow3D(position, timestamp, _params);
}

/**
 * @brief 更新三维速度估计，支持 IMU 加速度预测和位置校正。
 *
 * @param position 当前世界系位置测量，单位 m。
 * @param timestamp 当前位置采样时间戳，单位 us。
 * @param accel_body body FRD 加速度测量，包含重力，单位 m/s^2。
 * @param q_nb body 到世界系的姿态四元数。
 * @param params 速度估计参数；`method` 决定使用滑窗还是 Kalman。
 * @return true 表示 `velocity()` 输出有效；false 表示还未初始化完成或本次观测不可用。
 *
 * @usage HydroPositionControl 在 Kalman 模式下调用该重载；滑窗模式下 IMU 参数会被忽略。
 */
bool VelocityCalc::update(const matrix::Vector3f &position, hrt_abstime timestamp,
			  const matrix::Vector3f &accel_body, const matrix::Quatf &q_nb, const Params &params)
{
	setParams(params);

	if (!vectorFinite(position)) {
		reset();
		return false;
	}

	if (_params.method == Method::Kalman) {
		return updateKalman(position, timestamp, &accel_body, &q_nb, _params);
	}

	return updateSlidingWindow3D(position, timestamp, _params);
}

/**
 * @brief 仅用 IMU 量测做卡尔曼状态预测。
 *
 * @param timestamp IMU 预测时间戳，单位 us。
 * @param accel_body body FRD 加速度，包含重力，单位 m/s^2。
 * @param q_nb body 到世界系姿态四元数。
 * @param params 当前速度估计参数。
 * @return true 表示预测执行成功。
 */
bool VelocityCalc::predict(hrt_abstime timestamp, const matrix::Vector3f &accel_body, const matrix::Quatf &q_nb,
			   const Params &params)
{
	if (_params.method != params.method) {
		setParams(params);
	}

	if (!vectorFinite(accel_body) || !q_nb.isAllFinite() || (timestamp == 0)) {
		return false;
	}

	if (!_kf_initialized || _params.method != params.method) {
		return false;
	}

	setParams(params);
	predictKalman(timestamp, accel_body, q_nb);
	_position = _kalman.position();
	_velocity = _kalman.velocity();
	_accel_bias = _kalman.accelBias();
	_vel = _velocity(0);

	return true;
}

/**
 * @brief 仅用位置观测做卡尔曼修正。
 *
 * @param timestamp 位置观测时间戳，单位 us。
 * @param position 世界系位置，单位 m。
 * @param q_nb 可选的 body 到世界系姿态四元数。
 * @param params 当前速度估计参数。
 * @return true 表示修正完成并可用于速度输出。
 */
bool VelocityCalc::correct(hrt_abstime timestamp, const matrix::Vector3f &position, const matrix::Quatf *q_nb,
			   const Params &params)
{
	setParams(params);

	if (!vectorFinite(position) || (timestamp == 0)) {
		reset();
		return false;
	}

	if (_params.method != params.method) {
		return false;
	}

	if (!_kf_initialized) {
		matrix::Dcmf R_wr;
		R_wr.setIdentity();

		if (q_nb != nullptr && q_nb->isAllFinite()) {
			matrix::Quatf q_normalized = *q_nb;
			q_normalized.normalize();
			R_wr = matrix::Dcmf(q_normalized);
		}

		_kalman.reset(position, R_wr, matrix::Vector3f{}, matrix::Vector3f{}, kalmanCoreParams());
		_position = _kalman.position();
		_velocity = _kalman.velocity();
		_accel_bias = _kalman.accelBias();
		_kf_time = timestamp;
		_kf_initialized = true;
		_have_last_imu = false;

		return false;
	}

	matrix::Dcmf R_wr;
	R_wr.setIdentity();
	bool have_rigid_attitude = false;

	if (q_nb != nullptr && q_nb->isAllFinite()) {
		matrix::Quatf q_normalized(*q_nb);
		q_normalized.normalize();
		R_wr = matrix::Dcmf(q_normalized);
		have_rigid_attitude = true;
	}

	if (timestamp + static_cast<hrt_abstime>(OUT_OF_SEQUENCE_TOLERANCE_US) < _kf_time) {
		return false;
	}

	const bool updated = correctKalmanPosition(position, have_rigid_attitude ? &R_wr : nullptr);

	_position = _kalman.position();
	_velocity = _kalman.velocity();
	_accel_bias = _kalman.accelBias();
	_vel = _velocity(0);

	return updated;
}

/**
 * @brief 对旧一维接口的窗口样本做最小二乘直线拟合。
 *
 * @param count 参与拟合的样本数。
 * @param[out] slope 拟合斜率，即速度，单位 m/s。
 * @param[out] intercept 拟合截距，单位 m。
 * @param[out] rms 拟合残差 RMS，单位 m。
 * @return true 表示拟合成功；false 表示样本不足或时间分布退化。
 *
 * @usage `OneDimesionCalc()` 和一维跳点检测内部使用。
 */
bool VelocityCalc::fitLine(uint8_t count, double &slope, double &intercept, double &rms) const
{
	if ((count < 2) || (_window == 0)) {
		return false;
	}

	const uint8_t start = (_sample_count < _window) ? 0 : _index; // 当前窗口中最老样本的索引
	const hrt_abstime t0 = _time[start];                          // 拟合时间零点，避免绝对时间过大

	double sum_t = 0.0;  // sum(t)
	double sum_p = 0.0;  // sum(position)
	double sum_tt = 0.0; // sum(t * t)
	double sum_tp = 0.0; // sum(t * position)

	for (uint8_t i = 0; i < count; i++) {
		const uint8_t sample_index = (start + i) % _window;                    // 环形缓冲中的实际样本索引
		const double t = static_cast<double>(_time[sample_index] - t0) * 1e-6; // 相对时间，单位 s
		const double p = static_cast<double>(_pos[sample_index]);              // 位置样本，单位 m

		sum_t += t;
		sum_p += p;
		sum_tt += t * t;
		sum_tp += t * p;
	}

	const double n = static_cast<double>(count);              // 参与拟合的样本数
	const double denominator = n * sum_tt - sum_t * sum_t;    // 最小二乘斜率公式的分母

	if (denominator <= 1e-9) {
		return false;
	}

	slope = (n * sum_tp - sum_t * sum_p) / denominator;
	intercept = (sum_p - slope * sum_t) / n;

	double residual_square_sum = 0.0; // 残差平方和，用于计算 RMS

	for (uint8_t i = 0; i < count; i++) {
		const uint8_t sample_index = (start + i) % _window;                    // 环形缓冲中的实际样本索引
		const double t = static_cast<double>(_time[sample_index] - t0) * 1e-6; // 相对时间，单位 s
		const double p = static_cast<double>(_pos[sample_index]);              // 位置样本，单位 m
		const double residual = p - (intercept + slope * t);                   // 样本到拟合直线的残差，单位 m

		residual_square_sum += residual * residual;
	}

	rms = sqrt(residual_square_sum / n);
	return true;
}

/**
 * @brief 判断旧一维接口的新位置样本是否为跳点。
 *
 * @param position 新位置样本，单位 m。
 * @param timestamp 新样本采样时间戳，单位 us。
 * @param outlier_min_gate 跳点剔除最小门限，单位 m。
 * @return true 表示该样本相对当前趋势偏离过大，应拒绝；false 表示可接收。
 *
 * @usage 在写入一维滑窗前调用，连续拒绝过多会触发滑窗重置。
 */
bool VelocityCalc::isOutlier(float position, hrt_abstime timestamp, float outlier_min_gate) const
{
	if (_sample_count < MIN_OUTLIER_SAMPLES) {
		return false;
	}

	double slope = 0.0;     // 当前窗口拟合速度，单位 m/s
	double intercept = 0.0; // 当前窗口拟合位置截距，单位 m
	double rms = 0.0;       // 当前窗口拟合残差 RMS，单位 m

	if (!fitLine(_sample_count, slope, intercept, rms)) {
		return false;
	}

	const uint8_t start = (_sample_count < _window) ? 0 : _index;          // 当前窗口中最老样本的索引
	const double t = static_cast<double>(timestamp - _time[start]) *
			 1e-6; // 新样本相对窗口起点的时间，单位 s
	const double expected_position = intercept + slope *
					 t;               // 按当前趋势预测的新样本位置，单位 m
	const double residual = fabs(static_cast<double>(position) -
				     expected_position); // 新样本位置残差绝对值，单位 m
	const double min_gate = (PX4_ISFINITE(outlier_min_gate) && (outlier_min_gate > 0.0f)) ?
				static_cast<double>(outlier_min_gate) : static_cast<double>(DEFAULT_OUTLIER_MIN_GATE); // 用户给定的最小门限
	const double gate = fmax(min_gate, static_cast<double>(OUTLIER_SIGMA_GATE) *
				 rms); // 实际门限：最小门限和 RMS 自适应门限取大

	return residual > gate;
}

/**
 * @brief 使用三个独立的一维滑动窗口估计世界系三维速度。
 *
 * @param position 当前世界系三维位置，单位 m。
 * @param timestamp 当前位置采样时间戳，单位 us。
 * @param params 速度估计参数，使用其中的窗口长度和跳点门限。
 * @return true 表示 x/y/z 三个轴都已有有效速度；false 表示至少一个轴还未准备好。
 *
 * @usage `method == SlidingWindow` 时由 `update()` 调用，输出通过 `velocity()` 读取。
 */
bool VelocityCalc::updateSlidingWindow3D(const matrix::Vector3f &position, hrt_abstime timestamp, const Params &params)
{
	bool ready = true; // 三个轴是否都已经填满窗口并成功拟合

	for (uint8_t axis = 0; axis < 3; axis++) {
		ready = axisOneDimensionCalc(axis, params.sliding_window, position(axis), timestamp, params.outlier_min_gate) && ready;
	}

	_position = position;

	if (ready) {
		_velocity(0) = _axis_velocity[0];
		_velocity(1) = _axis_velocity[1];
		_velocity(2) = _axis_velocity[2];
		_vel = _velocity(0);
	}

	return ready;
}

/**
 * @brief 执行一次卡尔曼滤波更新：可选 IMU 预测，然后用位置观测校正。
 *
 * @param position 当前世界系位置观测，单位 m。
 * @param timestamp 当前观测时间戳，单位 us。
 * @param accel_body 可选 body FRD 加速度测量，包含重力，单位 m/s^2；为空时跳过新 IMU 预测。
 * @param q_nb 可选 body 到世界系姿态四元数；为空时跳过新 IMU 预测。
 * @param params 当前速度估计参数，用于识别算法模式并保持接口一致。
 * @return true 表示位置观测完成校正且 `velocity()` 可用；false 表示初始化中、乱序或观测被门限拒绝。
 *
 * @usage 该函数为内部入口；外部应调用公开的 `update()` 重载。
 */
bool VelocityCalc::updateKalman(const matrix::Vector3f &position, hrt_abstime timestamp,
				const matrix::Vector3f *accel_body, const matrix::Quatf *q_nb, const Params &params)
{
	if (!_kf_initialized || (_params.method != params.method)) {
		matrix::Dcmf R_wr; // 动捕刚体系 R 到世界系 W；当前 Hydro 假定 R 与 body/IMU 同向
		R_wr.setIdentity();

		if ((q_nb != nullptr) && q_nb->isAllFinite()) {
			matrix::Quatf q_normalized = *q_nb;
			q_normalized.normalize();
			R_wr = matrix::Dcmf(q_normalized);
		}

		_kalman.reset(position, R_wr, matrix::Vector3f{}, matrix::Vector3f{}, kalmanCoreParams());
		_position = _kalman.position();
		_velocity = _kalman.velocity();
		_accel_bias = _kalman.accelBias();
		_kf_time = timestamp;
		_kf_initialized = true;
		_have_last_imu = false;
		return false;
	}

	matrix::Dcmf R_wr; // 本帧动捕刚体系 R 到世界系 W；用于 12 维观测 H=[I 0 0 -R_WR]
	R_wr.setIdentity();
	bool have_rigid_attitude = false;

	if ((q_nb != nullptr) && q_nb->isAllFinite()) {
		matrix::Quatf q_normalized = *q_nb;
		q_normalized.normalize();
		R_wr = matrix::Dcmf(q_normalized);
		have_rigid_attitude = true;
	}

	if ((accel_body != nullptr) && (q_nb != nullptr) && vectorFinite(*accel_body) && q_nb->isAllFinite()) {
		predictKalman(timestamp, *accel_body, *q_nb);
	}

	if (timestamp > _kf_time) {
		if (_have_last_imu) {
			predictKalman(timestamp, _last_accel_body, _last_q_nb);

		} else {
			_kf_time = timestamp;
		}
	}

	if (timestamp + static_cast<hrt_abstime>(OUT_OF_SEQUENCE_TOLERANCE_US) < _kf_time) {
		return false;
	}

	const bool updated = correctKalmanPosition(position,
			     have_rigid_attitude ? &R_wr : nullptr); // 本次位置观测是否通过门限并完成校正

	_position = _kalman.position();
	_velocity = _kalman.velocity();
	_accel_bias = _kalman.accelBias();
	_vel = _velocity(0);

	return updated;
}

/**
 * @brief 将卡尔曼状态从当前时刻预测到指定 IMU 时刻。
 *
 * @param timestamp IMU 样本采样时间戳，单位 us。
 * @param accel_body body FRD 加速度测量，包含重力，单位 m/s^2。
 * @param q_nb body 到世界系姿态四元数。
 * @return true 表示执行了至少一步预测；false 表示未初始化或时间戳未前进。
 *
 * @usage 每次有可用 IMU 输入时调用；dt 过大时内部会拆成多个 `predictKalmanStep()`。
 */
bool VelocityCalc::predictKalman(hrt_abstime timestamp, const matrix::Vector3f &accel_body, const matrix::Quatf &q_nb)
{
	if (!_kf_initialized || (timestamp <= _kf_time)) {
		_last_accel_body = accel_body;
		_last_q_nb = q_nb;
		_have_last_imu = true;
		return false;
	}

	matrix::Quatf q_normalized = q_nb; // 归一化后的 body->world 姿态四元数
	q_normalized.normalize();
	const matrix::Dcmf R_nb(q_normalized);                          // body FRD 到世界系的方向余弦矩阵
	float remaining_dt = (timestamp - _kf_time) * 1e-6f;             // 需要预测推进的总时间，单位 s
	const float max_dt = math::max(_params.kalman.max_predict_dt, 1e-4f); // 单步预测最大 dt，防止大步积分

	while (remaining_dt > max_dt) {
		predictKalmanStep(max_dt, accel_body, R_nb);
		_kf_time += static_cast<hrt_abstime>(max_dt * 1e6f);
		remaining_dt -= max_dt;
	}

	if (remaining_dt > 0.f) {
		predictKalmanStep(remaining_dt, accel_body, R_nb);
		_kf_time = timestamp;
	}

	_last_accel_body = accel_body;
	_last_q_nb = q_normalized;
	_have_last_imu = true;
	return true;
}

/**
 * @brief 执行一个固定 dt 的卡尔曼预测积分和协方差传播。
 *
 * @param dt 预测步长，单位 s。
 * @param accel_body body FRD 加速度测量，包含重力，单位 m/s^2。
 * @param R_nb body FRD 到世界系的旋转矩阵。
 *
 * @usage 仅由 `predictKalman()` 内部调用；外部不应直接调用该函数。
 */
void VelocityCalc::predictKalmanStep(float dt, const matrix::Vector3f &accel_body, const matrix::Dcmf &R_nb)
{
	_kalman.predict(dt, accel_body, R_nb, kalmanCoreParams());
}

/**
 * @brief 使用世界系位置观测校正卡尔曼状态。
 *
 * @param position 当前世界系位置观测；有 R 时表示动捕刚体原点 p_WR，否则表示 IMU 原点 p_WI，单位 m。
 * @param R_rigid_to_world 可选动捕刚体系 R 到世界系 W 的旋转矩阵；非空时使用 12 维杆臂观测模型。
 * @return true 表示校正成功；false 表示创新协方差不可逆或观测未通过卡方门限。
 *
 * @usage 动捕/视觉位置更新时调用；Hydro 的 Kalman 路径应传入姿态以启用 p_WR = p_WI - R_WR*r_RI_R。
 */
bool VelocityCalc::correctKalmanPosition(const matrix::Vector3f &position, const matrix::Dcmf *R_rigid_to_world)
{
	if (R_rigid_to_world != nullptr) {
		return _kalman.correctMocapPosition(position, *R_rigid_to_world, kalmanCoreParams());
	}

	return _kalman.correctPosition(position, kalmanCoreParams());
}

/**
 * @brief 对卡尔曼参数做安全限幅并写入当前参数缓存。
 *
 * @param params 外部传入的卡尔曼参数。
 *
 * @usage `setParams()` 内部调用，避免噪声、初始方差或预测步长被设置到不合理范围。
 */
void VelocityCalc::applyKalmanParams(const KalmanParams &params)
{
	_params.kalman = params;
	_params.kalman.sigma_acc = math::max(params.sigma_acc, 0.001f);
	_params.kalman.sigma_acc_bias_rw = math::max(params.sigma_acc_bias_rw, 0.0001f);
	_params.kalman.sigma_lever_rw = math::max(params.sigma_lever_rw, 0.0f);
	_params.kalman.sigma_mocap_pos = math::max(params.sigma_mocap_pos, 0.0001f);
	_params.kalman.init_pos_std = math::max(params.init_pos_std, 0.0001f);
	_params.kalman.init_vel_std = math::max(params.init_vel_std, 0.001f);
	_params.kalman.init_bias_std = math::max(params.init_bias_std, 0.001f);
	_params.kalman.init_lever_std = math::max(params.init_lever_std, 0.0001f);
	_params.kalman.max_predict_dt = math::constrain(params.max_predict_dt, 0.001f, 0.1f);
	_params.kalman.mocap_gate_chi2 = math::max(params.mocap_gate_chi2, 1.f);
}

/**
 * @brief 将 VelocityCalc 参数转换为通用 Kalman 核心参数。
 *
 * @return 可直接传给 `Kalman::reset()`、`Kalman::predict()`、`Kalman::correctMocapPosition()` 的参数。
 *
 * @usage VelocityCalc 负责外部参数命名和限幅，Kalman 核心只关心通用滤波字段。
 */
Kalman::Params VelocityCalc::kalmanCoreParams() const
{
	Kalman::Params params{};
	params.gravity = _params.kalman.gravity;
	params.sigma_acc = _params.kalman.sigma_acc;
	params.sigma_acc_bias_rw = _params.kalman.sigma_acc_bias_rw;
	params.sigma_lever_rw = _params.kalman.sigma_lever_rw;
	params.sigma_position = _params.kalman.sigma_mocap_pos;
	params.lever_arm_RI_R = _params.kalman.lever_arm_RI_R;
	params.init_pos_std = _params.kalman.init_pos_std;
	params.init_vel_std = _params.kalman.init_vel_std;
	params.init_bias_std = _params.kalman.init_bias_std;
	params.init_lever_std = _params.kalman.init_lever_std;
	params.position_gate_chi2 = _params.kalman.mocap_gate_chi2;
	params.use_position_gate = _params.kalman.use_mocap_gate;
	return params;
}

/**
 * @brief 重置三轴滑动窗口中指定轴的状态。
 *
 * @param axis 轴编号，0=x，1=y，2=z。
 *
 * @usage 某一轴时间戳异常、输入非法或连续跳点过多时调用。
 */
void VelocityCalc::resetAxis(uint8_t axis)
{
	if (axis >= 3) {
		return;
	}

	_window3[axis] = 0;
	_sample_count3[axis] = 0;
	_index3[axis] = 0;
	_consecutive_rejects3[axis] = 0;
	_last_time3[axis] = 0;
	_axis_velocity[axis] = 0.f;
}

/**
 * @brief 更新三轴滑窗中指定轴的一维速度估计。
 *
 * @param axis 轴编号，0=x，1=y，2=z。
 * @param times 滑动窗口样本数，合法范围 2..100。
 * @param position 当前轴位置样本，单位 m。
 * @param timestamp 当前样本时间戳，单位 us；传 0 时内部使用当前系统时间。
 * @param outlier_min_gate 当前轴跳点剔除最小门限，单位 m。
 * @return true 表示该轴速度有效；false 表示样本不足、输入非法或样本被拒绝。
 *
 * @usage `updateSlidingWindow3D()` 对三个轴分别调用该函数。
 */
bool VelocityCalc::axisOneDimensionCalc(uint8_t axis, uint8_t times, float position, hrt_abstime timestamp,
					float outlier_min_gate)
{
	if ((axis >= 3) || (times < 2) || (times > 100) || !PX4_ISFINITE(position)) {
		resetAxis(axis);
		return false;
	}

	const hrt_abstime now = (timestamp != 0) ? timestamp :
				hrt_absolute_time(); // 当前轴位置样本的时间戳，单位 us

	if (_window3[axis] != times) {
		resetAxis(axis);
		_window3[axis] = times;
	}

	if (_sample_count3[axis] > 0) {
		const float dt = (now - _last_time3[axis]) * 1e-6f; // 当前轴与上一帧的采样间隔，单位 s

		if ((now <= _last_time3[axis]) || (dt > MAX_SAMPLE_INTERVAL)) {
			resetAxis(axis);
			_window3[axis] = times;
		}
	}

	if (axisIsOutlier(axis, position, now, outlier_min_gate)) {
		_consecutive_rejects3[axis]++;

		if (_consecutive_rejects3[axis] >= MAX_CONSECUTIVE_REJECTS) {
			resetAxis(axis);
			_window3[axis] = times;
		}

		return false;
	}

	_pos3[axis][_index3[axis]] = position;
	_time3[axis][_index3[axis]] = now;
	_last_time3[axis] = now;
	_index3[axis] = (_index3[axis] + 1) % _window3[axis];
	_consecutive_rejects3[axis] = 0;

	if (_sample_count3[axis] < _window3[axis]) {
		_sample_count3[axis]++;
	}

	if (_sample_count3[axis] < _window3[axis]) {
		return false;
	}

	double slope = 0.0;     // 当前轴线性拟合斜率，即该轴速度，单位 m/s
	double intercept = 0.0; // 当前轴线性拟合截距，单位 m
	double rms = 0.0;       // 当前轴线性拟合残差 RMS，单位 m

	if (!axisFitLine(axis, _sample_count3[axis], slope, intercept, rms)) {
		return false;
	}

	_axis_velocity[axis] = static_cast<float>(slope);
	return true;
}

/**
 * @brief 对三轴滑窗中指定轴的窗口样本做最小二乘直线拟合。
 *
 * @param axis 轴编号，0=x，1=y，2=z。
 * @param count 参与拟合的样本数。
 * @param[out] slope 当前轴速度，单位 m/s。
 * @param[out] intercept 当前轴拟合截距，单位 m。
 * @param[out] rms 当前轴拟合残差 RMS，单位 m。
 * @return true 表示拟合成功；false 表示轴编号非法、样本不足或时间分布退化。
 *
 * @usage 三轴滑窗速度输出和三轴跳点检测内部使用。
 */
bool VelocityCalc::axisFitLine(uint8_t axis, uint8_t count, double &slope, double &intercept, double &rms) const
{
	if ((axis >= 3) || (count < 2) || (_window3[axis] == 0)) {
		return false;
	}

	const uint8_t start = (_sample_count3[axis] < _window3[axis]) ? 0 : _index3[axis]; // 当前轴窗口最老样本索引
	const hrt_abstime t0 =
		_time3[axis][start];                                        // 当前轴拟合时间零点，单位 us

	double sum_t = 0.0;  // 当前轴 sum(t)
	double sum_p = 0.0;  // 当前轴 sum(position)
	double sum_tt = 0.0; // 当前轴 sum(t * t)
	double sum_tp = 0.0; // 当前轴 sum(t * position)

	for (uint8_t i = 0; i < count; i++) {
		const uint8_t sample_index = (start + i) % _window3[axis];                         // 当前轴环形缓冲实际索引
		const double t = static_cast<double>(_time3[axis][sample_index] - t0) * 1e-6;       // 当前轴相对时间，单位 s
		const double p = static_cast<double>(_pos3[axis][sample_index]);                    // 当前轴位置样本，单位 m

		sum_t += t;
		sum_p += p;
		sum_tt += t * t;
		sum_tp += t * p;
	}

	const double n = static_cast<double>(count);           // 当前轴参与拟合的样本数
	const double denominator = n * sum_tt - sum_t * sum_t; // 当前轴最小二乘斜率公式分母

	if (denominator <= 1e-9) {
		return false;
	}

	slope = (n * sum_tp - sum_t * sum_p) / denominator;
	intercept = (sum_p - slope * sum_t) / n;

	double residual_square_sum = 0.0; // 当前轴残差平方和，用于计算 RMS

	for (uint8_t i = 0; i < count; i++) {
		const uint8_t sample_index = (start + i) % _window3[axis];                   // 当前轴环形缓冲实际索引
		const double t = static_cast<double>(_time3[axis][sample_index] - t0) * 1e-6; // 当前轴相对时间，单位 s
		const double p = static_cast<double>(_pos3[axis][sample_index]);              // 当前轴位置样本，单位 m
		const double residual = p - (intercept + slope * t);                          // 当前轴样本残差，单位 m

		residual_square_sum += residual * residual;
	}

	rms = sqrt(residual_square_sum / n);
	return true;
}

/**
 * @brief 判断三轴滑窗中指定轴的新样本是否为跳点。
 *
 * @param axis 轴编号，0=x，1=y，2=z。
 * @param position 当前轴新位置样本，单位 m。
 * @param timestamp 当前样本时间戳，单位 us。
 * @param outlier_min_gate 当前轴跳点剔除最小门限，单位 m。
 * @return true 表示新样本偏离当前趋势过大，应拒绝；false 表示可接收。
 *
 * @usage 在写入三轴滑窗前调用，减少动捕/视觉位置跳变对速度估计的冲击。
 */
bool VelocityCalc::axisIsOutlier(uint8_t axis, float position, hrt_abstime timestamp, float outlier_min_gate) const
{
	if ((axis >= 3) || (_sample_count3[axis] < MIN_OUTLIER_SAMPLES)) {
		return false;
	}

	double slope = 0.0;     // 当前轴窗口拟合速度，单位 m/s
	double intercept = 0.0; // 当前轴窗口拟合位置截距，单位 m
	double rms = 0.0;       // 当前轴窗口拟合残差 RMS，单位 m

	if (!axisFitLine(axis, _sample_count3[axis], slope, intercept, rms)) {
		return false;
	}

	const uint8_t start = (_sample_count3[axis] < _window3[axis]) ? 0 :
			      _index3[axis];          // 当前轴窗口最老样本索引
	const double t = static_cast<double>(timestamp - _time3[axis][start]) *
			 1e-6;               // 新样本相对当前轴窗口起点的时间，单位 s
	const double expected_position = intercept + slope *
					 t;                                     // 当前轴按趋势预测的位置，单位 m
	const double residual = fabs(static_cast<double>(position) -
				     expected_position);             // 当前轴新样本残差绝对值，单位 m
	const double min_gate = (PX4_ISFINITE(outlier_min_gate) && (outlier_min_gate > 0.0f)) ?
				static_cast<double>(outlier_min_gate) : static_cast<double>(DEFAULT_OUTLIER_MIN_GATE); // 当前轴最小跳变门限
	const double gate = fmax(min_gate, static_cast<double>(OUTLIER_SIGMA_GATE) *
				 rms);                 // 当前轴最终跳变门限

	return residual > gate;
}

/**
 * @brief 检查三维向量每个元素是否都是有限值。
 *
 * @param v 待检查的三维向量。
 * @return true 表示三个元素均为 finite；false 表示存在 NaN 或 Inf。
 *
 * @usage 对传感器输入做轻量级有效性检查。
 */
bool VelocityCalc::vectorFinite(const matrix::Vector3f &v)
{
	return PX4_ISFINITE(v(0)) && PX4_ISFINITE(v(1)) && PX4_ISFINITE(v(2));
}
