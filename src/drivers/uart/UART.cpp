/****************************************************************************
 *
 *   Copyright (c) 2017-2021 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "UART.hpp"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>

namespace
{

static constexpr uint8_t MINIMUM_DIFFERENTIAL_FIX_TYPE{4}; ///< Hydro 可接受的最低 DGPS fix_type。
static constexpr float MEDIUM_HORIZONTAL_POSITION_STD_M{4.f}; ///< MEDIUM 经纬度标准差上限，允许短时 PSRDIFF 回退，单位 m。
static constexpr float HIGH_HORIZONTAL_POSITION_STD_M{0.2f}; ///< HIGH 经纬度标准差上限，单位 m。
static constexpr float MEDIUM_ALTITUDE_STD_M{10.f}; ///< MEDIUM 高度标准差上限，允许短时 PSRDIFF 回退，单位 m。
static constexpr float HIGH_ALTITUDE_STD_M{0.5f}; ///< HIGH 高度标准差上限，单位 m。
static constexpr float MEDIUM_SPEED_STD_M_S{0.5f}; ///< MEDIUM 水平/垂向速度标准差上限，单位 m/s。
static constexpr float HIGH_SPEED_STD_M_S{0.2f}; ///< HIGH 水平/垂向速度标准差上限，单位 m/s。
static constexpr float MEDIUM_POSITION_DIFF_AGE_S{5.f}; ///< MEDIUM 差分位置改正最大龄期，单位 s。
static constexpr float HIGH_POSITION_DIFF_AGE_S{2.f}; ///< HIGH 差分位置改正最大龄期，单位 s。
static constexpr float MEDIUM_POSITION_SOLUTION_AGE_S{0.5f}; ///< MEDIUM 位置解最大龄期，单位 s。
static constexpr float HIGH_POSITION_SOLUTION_AGE_S{0.2f}; ///< HIGH 位置解最大龄期，单位 s。
static constexpr float MEDIUM_VELOCITY_LATENCY_S{0.5f}; ///< MEDIUM 速度最大延迟，单位 s。
static constexpr float HIGH_VELOCITY_LATENCY_S{0.2f}; ///< HIGH 速度最大延迟，单位 s。
static constexpr float MEDIUM_VELOCITY_DIFF_AGE_S{5.f}; ///< MEDIUM 速度差分龄期上限，单位 s。
static constexpr float HIGH_VELOCITY_DIFF_AGE_S{2.f}; ///< HIGH 速度差分龄期上限，单位 s。
static constexpr float COURSE_MINIMUM_SPEED_M_S{0.05f}; ///< 低于该地速时对地航迹方向没有可靠物理意义。
static constexpr float PI_RAD_F{3.14159265358979323846f}; ///< course_rad 合法范围的圆周率上界。

/**
 * @brief 功能：返回两个逐字段有效性等级中的较低者。
 * @param first 输入参数：第一个 rtk_gps_s::DATA_VALIDITY_* 等级。
 * @param second 输入参数：第二个 rtk_gps_s::DATA_VALIDITY_* 等级。
 * @return 输出：数值较低、即更保守的有效性等级。
 * @usage 组合经纬度、North/East 速度等必须同时成立的分量时调用。
 */
uint8_t minimum_validity(uint8_t first, uint8_t second)
{
	return first < second ? first : second;
}

/**
 * @brief 功能：把 DATA_VALIDITY_* 数值转换为诊断文本。
 * @param validity 输入参数：逐字段有效性等级。
 * @return 输出：INVALID、LOW、MEDIUM、HIGH 或 UNKNOWN 静态字符串。
 * @usage UART::mx_print_info() 在每个数值旁打印等级时调用。
 */
const char *validity_name(uint8_t validity)
{
	switch (validity) {
	case rtk_gps_s::DATA_VALIDITY_INVALID:
		return "INVALID";

	case rtk_gps_s::DATA_VALIDITY_LOW:
		return "LOW";

	case rtk_gps_s::DATA_VALIDITY_MEDIUM:
		return "MEDIUM";

	case rtk_gps_s::DATA_VALIDITY_HIGH:
		return "HIGH";

	default:
		return "UNKNOWN";
	}
}

/**
 * @brief 功能：把 BESTNAVA 解状态枚举转换为诊断文本。
 * @param status 输入参数：rtk_gps_s::SOLUTION_STATUS_* 数值。
 * @return 输出：协议状态名称静态字符串。
 * @usage UART::mx_print_info() 显示位置解和速度解原始状态时调用。
 */
const char *solution_status_name(uint8_t status)
{
	switch (status) {
	case rtk_gps_s::SOLUTION_STATUS_COMPUTED:
		return "SOL_COMPUTED";

	case rtk_gps_s::SOLUTION_STATUS_INSUFFICIENT_OBS:
		return "INSUFFICIENT_OBS";

	case rtk_gps_s::SOLUTION_STATUS_NO_CONVERGENCE:
		return "NO_CONVERGENCE";

	case rtk_gps_s::SOLUTION_STATUS_COV_TRACE:
		return "COV_TRACE";

	default:
		return "UNKNOWN";
	}
}

/**
 * @brief 功能：把 BESTNAVA 位置/速度类型枚举转换为诊断文本。
 * @param type 输入参数：rtk_gps_s::SOLUTION_TYPE_* 数值。
 * @return 输出：协议类型名称静态字符串。
 * @usage UART::mx_print_info() 显示 pos type 和 vel type 时调用。
 */
const char *solution_type_name(uint8_t type)
{
	switch (type) {
	case rtk_gps_s::SOLUTION_TYPE_NONE: return "NONE";

	case rtk_gps_s::SOLUTION_TYPE_FIXEDPOS: return "FIXEDPOS";

	case rtk_gps_s::SOLUTION_TYPE_FIXEDHEIGHT: return "FIXEDHEIGHT";

	case rtk_gps_s::SOLUTION_TYPE_DOPPLER_VELOCITY: return "DOPPLER_VELOCITY";

	case rtk_gps_s::SOLUTION_TYPE_SINGLE: return "SINGLE";

	case rtk_gps_s::SOLUTION_TYPE_PSRDIFF: return "PSRDIFF";

	case rtk_gps_s::SOLUTION_TYPE_SBAS: return "SBAS";

	case rtk_gps_s::SOLUTION_TYPE_L1_FLOAT: return "L1_FLOAT";

	case rtk_gps_s::SOLUTION_TYPE_IONOFREE_FLOAT: return "IONOFREE_FLOAT";

	case rtk_gps_s::SOLUTION_TYPE_NARROW_FLOAT: return "NARROW_FLOAT";

	case rtk_gps_s::SOLUTION_TYPE_L1_INT: return "L1_INT";

	case rtk_gps_s::SOLUTION_TYPE_WIDE_INT: return "WIDE_INT";

	case rtk_gps_s::SOLUTION_TYPE_NARROW_INT: return "NARROW_INT";

	case rtk_gps_s::SOLUTION_TYPE_INS: return "INS";

	case rtk_gps_s::SOLUTION_TYPE_INS_PSRSP: return "INS_PSRSP";

	case rtk_gps_s::SOLUTION_TYPE_INS_PSRDIFF: return "INS_PSRDIFF";

	case rtk_gps_s::SOLUTION_TYPE_INS_RTKFLOAT: return "INS_RTKFLOAT";

	case rtk_gps_s::SOLUTION_TYPE_INS_RTKFIXED: return "INS_RTKFIXED";

	case rtk_gps_s::SOLUTION_TYPE_PPP_CONVERGING: return "PPP_CONVERGING";

	case rtk_gps_s::SOLUTION_TYPE_PPP: return "PPP";

	default: return "UNKNOWN";
	}
}

/**
 * @brief 功能：依据 BESTNAVA 位置状态、类型、标准差和龄期给一个位置分量分级。
 * @param report 输入参数：已解码但尚未评估有效性的 BESTNAVA 报告。
 * @param value_finite 输入参数：该位置分量数值和物理范围是否可用。
 * @param standard_deviation 输入参数：该分量的 1-sigma 标准差。
 * @param medium_std_limit 输入参数：MEDIUM 等级标准差上限。
 * @param high_std_limit 输入参数：HIGH 等级标准差上限。
 * @return 输出：rtk_gps_s::DATA_VALIDITY_* 等级。
 * @usage evaluate_report_validity() 分别评估纬度、经度和高度。
 */
uint8_t bestnava_position_component_validity(const rtk_gps_s &report, bool value_finite,
		float standard_deviation, float medium_std_limit, float high_std_limit)
{
	if (!value_finite || report.position_solution_status != rtk_gps_s::SOLUTION_STATUS_COMPUTED
	    || report.position_type == rtk_gps_s::SOLUTION_TYPE_NONE
	    || report.position_type == rtk_gps_s::SOLUTION_TYPE_UNKNOWN || report.fix_type < 3) {
		return rtk_gps_s::DATA_VALIDITY_INVALID;
	}

	uint8_t validity = rtk_gps_s::DATA_VALIDITY_LOW;

	if (report.fix_type >= 6) {
		validity = rtk_gps_s::DATA_VALIDITY_HIGH;

	} else if (report.fix_type >= MINIMUM_DIFFERENTIAL_FIX_TYPE) {
		validity = rtk_gps_s::DATA_VALIDITY_MEDIUM;
	}

	const bool common_quality_valid = std::isfinite(standard_deviation) && standard_deviation >= 0.f
					  && std::isfinite(report.position_solution_age_s) && report.position_solution_age_s >= 0.f;
	const bool differential_age_valid = report.fix_type < MINIMUM_DIFFERENTIAL_FIX_TYPE
					    || (std::isfinite(report.position_differential_age_s)
						&& report.position_differential_age_s >= 0.f);

	if (!common_quality_valid || !differential_age_valid || standard_deviation > medium_std_limit
	    || report.position_solution_age_s > MEDIUM_POSITION_SOLUTION_AGE_S
	    || (report.fix_type >= MINIMUM_DIFFERENTIAL_FIX_TYPE
		&& report.position_differential_age_s > MEDIUM_POSITION_DIFF_AGE_S)) {
		return rtk_gps_s::DATA_VALIDITY_LOW;
	}

	if (validity == rtk_gps_s::DATA_VALIDITY_HIGH
	    && (!report.rtk_solution_checked || standard_deviation > high_std_limit
		|| report.position_solution_age_s > HIGH_POSITION_SOLUTION_AGE_S
		|| report.position_differential_age_s > HIGH_POSITION_DIFF_AGE_S)) {
		validity = rtk_gps_s::DATA_VALIDITY_MEDIUM;
	}

	return validity;
}

/**
 * @brief 功能：依据 BESTNAVA 速度状态、类型、标准差、延迟和龄期给一个速度分量分级。
 * @param report 输入参数：已解码但尚未评估有效性的 BESTNAVA 报告。
 * @param value_finite 输入参数：该速度分量数值和物理范围是否可用。
 * @param standard_deviation 输入参数：该速度分量对应的标准差。
 * @return 输出：rtk_gps_s::DATA_VALIDITY_* 等级。
 * @usage evaluate_report_validity() 分别评估水平速度和垂向速度。
 */
uint8_t bestnava_velocity_component_validity(const rtk_gps_s &report, bool value_finite,
		float standard_deviation)
{
	if (!value_finite || report.velocity_solution_status != rtk_gps_s::SOLUTION_STATUS_COMPUTED
	    || report.velocity_type == rtk_gps_s::SOLUTION_TYPE_NONE
	    || report.velocity_type == rtk_gps_s::SOLUTION_TYPE_UNKNOWN) {
		return rtk_gps_s::DATA_VALIDITY_INVALID;
	}

	const bool quality_fields_valid = std::isfinite(standard_deviation) && standard_deviation >= 0.f
					  && std::isfinite(report.velocity_latency_s) && report.velocity_latency_s >= 0.f
					  && std::isfinite(report.velocity_differential_age_s)
					  && report.velocity_differential_age_s >= 0.f;

	if (!quality_fields_valid || standard_deviation > MEDIUM_SPEED_STD_M_S
	    || report.velocity_latency_s > MEDIUM_VELOCITY_LATENCY_S
	    || report.velocity_differential_age_s > MEDIUM_VELOCITY_DIFF_AGE_S) {
		return rtk_gps_s::DATA_VALIDITY_LOW;
	}

	if (standard_deviation <= HIGH_SPEED_STD_M_S && report.velocity_latency_s <= HIGH_VELOCITY_LATENCY_S
	    && report.velocity_differential_age_s <= HIGH_VELOCITY_DIFF_AGE_S) {
		return rtk_gps_s::DATA_VALIDITY_HIGH;
	}

	return rtk_gps_s::DATA_VALIDITY_MEDIUM;
}

/**
 * @brief 功能：在 UART 发布层为解码报告填写每个数据的有效性等级和兼容 bool 标志。
 * @param report 输入输出参数：解析器原始报告；函数只添加可靠性判断，不改写原始数值。
 * @return 无。
 * @usage cache_and_publish_report() 在缓存和融合前调用；BESTNAVA 解析器本身不得调用。
 */
void evaluate_report_validity(rtk_gps_s &report)
{
	if (report.source != rtk_gps_s::SOURCE_BESTNAVA) {
		// 旧 NMEA 协议没有 BESTNAVA 标准差字段；保持原 bool 语义并映射为 HIGH 以兼容备用输入。
		report.latitude_validity = report.position_valid ? rtk_gps_s::DATA_VALIDITY_HIGH :
					   rtk_gps_s::DATA_VALIDITY_INVALID;
		report.longitude_validity = report.latitude_validity;
		report.altitude_validity = report.altitude_valid ? rtk_gps_s::DATA_VALIDITY_HIGH :
					   rtk_gps_s::DATA_VALIDITY_INVALID;
		report.speed_validity = report.velocity_valid ? rtk_gps_s::DATA_VALIDITY_HIGH :
					rtk_gps_s::DATA_VALIDITY_INVALID;
		report.velocity_n_validity = report.velocity_ne_valid ? rtk_gps_s::DATA_VALIDITY_HIGH :
					     rtk_gps_s::DATA_VALIDITY_INVALID;
		report.velocity_e_validity = report.velocity_n_validity;
		report.course_validity = report.course_valid ? rtk_gps_s::DATA_VALIDITY_HIGH :
					 rtk_gps_s::DATA_VALIDITY_INVALID;
		report.velocity_down_validity = report.velocity_down_valid ? rtk_gps_s::DATA_VALIDITY_HIGH :
						rtk_gps_s::DATA_VALIDITY_INVALID;
		return;
	}

	const bool latitude_in_range = std::isfinite(report.latitude_deg)
				       && report.latitude_deg >= -90.0 && report.latitude_deg <= 90.0;
	const bool longitude_in_range = std::isfinite(report.longitude_deg)
					&& report.longitude_deg >= -180.0 && report.longitude_deg <= 180.0;
	const bool altitude_finite = std::isfinite(report.altitude_msl_m);
	report.latitude_validity = bestnava_position_component_validity(report, latitude_in_range,
				   report.latitude_std_m, MEDIUM_HORIZONTAL_POSITION_STD_M, HIGH_HORIZONTAL_POSITION_STD_M);
	report.longitude_validity = bestnava_position_component_validity(report, longitude_in_range,
				    report.longitude_std_m, MEDIUM_HORIZONTAL_POSITION_STD_M, HIGH_HORIZONTAL_POSITION_STD_M);
	report.altitude_validity = bestnava_position_component_validity(report, altitude_finite,
				   report.altitude_std_m, MEDIUM_ALTITUDE_STD_M, HIGH_ALTITUDE_STD_M);

	const bool speed_in_range = std::isfinite(report.speed_m_s) && report.speed_m_s >= 0.f;
	const bool velocity_n_finite = std::isfinite(report.velocity_ne_m_s[0]);
	const bool velocity_e_finite = std::isfinite(report.velocity_ne_m_s[1]);
	const bool velocity_down_finite = std::isfinite(report.velocity_down_m_s);
	const bool course_in_range = std::isfinite(report.course_rad)
				     && report.course_rad >= -PI_RAD_F && report.course_rad <= PI_RAD_F
				     && speed_in_range && report.speed_m_s > COURSE_MINIMUM_SPEED_M_S;
	report.speed_validity = bestnava_velocity_component_validity(report, speed_in_range,
				report.horizontal_speed_std_m_s);
	report.course_validity = bestnava_velocity_component_validity(report, course_in_range,
				 report.horizontal_speed_std_m_s);
	const uint8_t horizontal_vector_validity = minimum_validity(report.speed_validity,
			report.course_validity);
	report.velocity_n_validity = velocity_n_finite ? horizontal_vector_validity :
				     rtk_gps_s::DATA_VALIDITY_INVALID;
	report.velocity_e_validity = velocity_e_finite ? horizontal_vector_validity :
				     rtk_gps_s::DATA_VALIDITY_INVALID;
	report.velocity_down_validity = bestnava_velocity_component_validity(report, velocity_down_finite,
					report.vertical_speed_std_m_s);

	report.position_data_valid = latitude_in_range && longitude_in_range;
	report.position_valid = report.latitude_validity > rtk_gps_s::DATA_VALIDITY_INVALID
				&& report.longitude_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	report.altitude_valid = report.altitude_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	report.velocity_valid = report.speed_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	report.velocity_ne_valid = report.velocity_n_validity > rtk_gps_s::DATA_VALIDITY_INVALID
				   && report.velocity_e_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	report.course_valid = report.course_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	report.velocity_down_valid = report.velocity_down_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
}

/**
 * @brief 功能：把 PX4 fix_type 数值转换为差分定位状态文本。
 * @param fix_type 输入参数：当前 rtk_gps.fix_type。
 * @return 输出：指向静态 fix 类型名称字符串的指针。
 * @usage UART::mx_print_info() 显示无解、3D、DGPS、RTK float 或 RTK fixed 时调用。
 */
const char *fix_type_name(uint8_t fix_type)
{
	switch (fix_type) {
	case 2:
		return "2D";

	case 3:
		return "3D";

	case 4:
		return "DGPS";

	case 5:
		return "RTK float";

	case 6:
		return "RTK fixed";

	case 0:
	case 1:
		return "no fix";

	default:
		return "unknown";
	}
}

} // namespace

// 构造函数
UART::UART(const char *port) :
	ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port))
{
	// store port name
	strncpy(_port, port, sizeof(_port) - 1);

	// enforce null termination
	_port[sizeof(_port) - 1] = '\0';

}

// 析构函数
UART::~UART()
{
	// make sure we are truly inactive
	stop();

	perf_free(_sample_perf); // 性能计数器，用于测量任务的执行时间或性能
	perf_free(_comms_errors); // 性能计数器，用于记录通信错误的数量
}

/**
 * @brief 功能：初始化串口并启动周期接收任务。
 * @param 无；设备路径由构造函数保存。
 * @return PX4_OK 表示启动成功，负值表示串口初始化失败。
 * @usage uart start 创建对象后调用一次。
 */
int UART::init()
{
	const int ret = open_serial_port();

	if (ret == PX4_OK) {
		start();
	}

	return ret;
}

/**
 * @brief 功能：打开并配置 115200 8N1 raw 串口。
 * @param 无；使用 _port 指定的串口设备。
 * @return PX4_OK 表示描述符可用，负值表示 open 或 termios 配置失败。
 * @usage 首次 init() 以及运行中 I/O 故障后的 Run() 恢复路径调用。
 */
int UART::open_serial_port()
{
	if (_fd >= 0) {
		return PX4_OK;
	}

	_fd = ::open(_port, O_RDWR | O_NOCTTY);

	if (_fd < 0) {
		PX4_ERR("Error opening fd");
		return -errno;
	}

	termios uart_config{};
	int termios_state{};
	int ret = PX4_OK;

	if ((termios_state = tcgetattr(_fd, &uart_config)) < 0) {
		PX4_ERR("CFG: %d GETATTR", termios_state);
		ret = -errno;

	} else if ((termios_state = cfsetispeed(&uart_config, B115200)) < 0) {
		PX4_ERR("CFG: %d ISPD", termios_state);
		ret = -errno;

	} else if ((termios_state = cfsetospeed(&uart_config, B115200)) < 0) {
		PX4_ERR("CFG: %d OSPD", termios_state);
		ret = -errno;

	} else {
		uart_config.c_cflag |= (CLOCAL | CREAD);
		uart_config.c_cflag &= ~CSIZE;
		uart_config.c_cflag |= CS8;
		uart_config.c_cflag &= ~PARENB;
		uart_config.c_cflag &= ~CSTOPB;
		uart_config.c_cflag &= ~CRTSCTS;
		uart_config.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
		uart_config.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
		uart_config.c_oflag &= ~(OPOST | ONLCR);
		uart_config.c_cc[VMIN] = 1;
		uart_config.c_cc[VTIME] = 1;

		if ((termios_state = tcsetattr(_fd, TCSANOW, &uart_config)) < 0) {
			PX4_ERR("baud %d ATTR", termios_state);
			ret = -errno;
		}
	}

	if (ret != PX4_OK) {
		::close(_fd);
		_fd = -1;
	}

	return ret;
}

static char readbuf[UART_DATA_LEN] {};  // 用于存储从串口读取的数据
static unsigned readlen = UART_DATA_LEN - 1; // 读取的最大字节数，确保缓冲区不会溢出

/**********************测试***********************/
// static double distance = 0;
// static double last_lat = 0, last_lng = 0;
// static uint32_t first_init = 0;
/**********************测试***********************/

int UART::collect()
{
	perf_begin(_sample_perf);

	if (_fd < 0) {
		perf_end(_sample_perf);
		return -ENODEV;
	}

	// clear buffer if last read was too long ago
	int64_t read_elapsed = hrt_elapsed_time(
				       &_last_read); // 计算前后两次读取所需的时间差，用于判断是否需要清空缓冲区
	int ret = 0; // 读取的正的非零字节数

	// Check the number of bytes available in the buffer
	int bytes_available = 0; // 缓冲区未被解析的字节数

	if (::ioctl(_fd, FIONREAD, (unsigned long)&bytes_available) < 0) {
		perf_count(_comms_errors);
		perf_end(_sample_perf);
		return -errno;
	}

	if (!bytes_available) {
		// last_time = hrt_absolute_time();
		perf_end(_sample_perf);
		return 0;
	}

	// now_time = hrt_absolute_time();
	// double freq = 1e6 / ((double)1.0f * (now_time - last_time));
	// last_time = now_time;
	// parse entire buffer 解析缓冲区中的数据
	do {
		// read from the sensor(uart buffer)
		ret = ::read(_fd, &readbuf[0], readlen);

		if (ret < 0) {
			PX4_ERR("read err: %d", ret);
			perf_count(_comms_errors);
			perf_end(_sample_perf);

			// only throw an error if we time out
			if (read_elapsed > (kCONVERSIONINTERVAL * 2)) {
				/* flush anything in RX buffer */
				tcflush(_fd, TCIFLUSH);
				return ret;

			} else {
				return -EAGAIN;
			}
		}

		if (ret == 0) {
			// FIONREAD 与 read() 之间设备状态可能变化；零字节时结束本轮，禁止空转死循环。
			break;
		}

		_last_read = hrt_absolute_time();

		// parse buffer
		// 解析器输出必须使用独立临时对象；_rtk_gps 保存最后一次真正发布的融合报告，不能被 GGA/BESTNAVA 原始帧改写。
		rtk_gps_s parsed_report{};

		for (int i = 0; i < ret; i++) {
			if (rtk_gps_parse(static_cast<uint8_t>(readbuf[i]), &_parser_state, &parsed_report)) {
				const hrt_abstime reception_timestamp = hrt_absolute_time();
				timestamp_parser_report(parsed_report, reception_timestamp);
				cache_and_publish_report(parsed_report);
			}
		}

		// bytes left to parse
		bytes_available = (ret < bytes_available) ? bytes_available - ret : 0;

	} while (bytes_available > 0);

	perf_end(_sample_perf);
	return PX4_OK;
}

/**
 * @brief 功能：每个固定窗口根据累计帧头计数计算 RMC、GGA 和 BESTNAVA 接收频率。
 * @param now 输入参数：当前 HRT 时间，单位 us。
 * @return 无；更新 _frame_header_rates，计数差使用无符号减法兼容累计计数回绕。
 * @usage Run() 每周期调用，即使本周期没有串口字节也会推进窗口并在断流后得到 0 Hz。
 */
void UART::update_frame_header_rates(hrt_abstime now)
{
	if (_frame_header_rates.window_start == 0 || now < _frame_header_rates.window_start) {
		_frame_header_rates.window_start = now;
		_frame_header_rates.rmc_count_at_start = _parser_state.rmc_headers_seen;
		_frame_header_rates.gga_count_at_start = _parser_state.gga_headers_seen;
		_frame_header_rates.bestnava_count_at_start = _parser_state.bestnava_headers_seen;
		_frame_header_rates.valid = false;
		return;
	}

	const hrt_abstime elapsed_us = now - _frame_header_rates.window_start;

	if (elapsed_us < FRAME_RATE_WINDOW_US) {
		return;
	}

	const float count_to_hz = 1000000.f / static_cast<float>(elapsed_us);
	_frame_header_rates.rmc_hz =
		static_cast<float>(_parser_state.rmc_headers_seen - _frame_header_rates.rmc_count_at_start) * count_to_hz;
	_frame_header_rates.gga_hz =
		static_cast<float>(_parser_state.gga_headers_seen - _frame_header_rates.gga_count_at_start) * count_to_hz;
	_frame_header_rates.bestnava_hz =
		static_cast<float>(_parser_state.bestnava_headers_seen - _frame_header_rates.bestnava_count_at_start) * count_to_hz;
	_frame_header_rates.last_window_duration = elapsed_us;
	_frame_header_rates.window_start = now;
	_frame_header_rates.rmc_count_at_start = _parser_state.rmc_headers_seen;
	_frame_header_rates.gga_count_at_start = _parser_state.gga_headers_seen;
	_frame_header_rates.bestnava_count_at_start = _parser_state.bestnava_headers_seen;
	_frame_header_rates.valid = true;
}

/**
 * @brief 功能：打印最近一个完整窗口内 BESTNAVA 帧头的接收频率。
 * @param 无。
 * @return 无；结果写到 PX4 shell，首个窗口完成前打印 warming up。
 * @usage mx_print_info() 首先调用，允许在尚无有效定位报告时查看原始协议到达情况。
 */
void UART::print_frame_header_rates() const
{
	if (!_frame_header_rates.valid) {
		// 打印频率统计预热状态：驱动启动后尚未完成首个 1 s 窗口，并给出至少需要等待的秒数。
		printf("Frame header rates: warming up (wait at least %.1f s)\n",
		       static_cast<double>(FRAME_RATE_WINDOW_US) * 1e-6);
		return;
	}

	// 打印最近完整窗口的实际时长和 ASCII `#BESTNAVA,` 帧头频率；CRC 失败帧也计入帧头频率。
	printf("BESTNAVA header rate (last %.2f s): %.2f Hz\n",
	       static_cast<double>(_frame_header_rates.last_window_duration) * 1e-6,
	       static_cast<double>(_frame_header_rates.bestnava_hz));
}

/**
 * @brief 功能：给原始协议报告填写位置、高度和速度的独立采样时间。
 * @param report 输入输出参数：刚由解析器生成的 RMC、GGA 或 BESTNAVA 报告。
 * @param reception_timestamp 输入参数：完整帧收齐时的 HRT 时间，单位 us。
 * @return 无。
 * @usage 缓存和字段融合前调用；BESTNAVA 速度时间会额外减去协议 latency。
 */
void UART::timestamp_parser_report(rtk_gps_s &report, hrt_abstime reception_timestamp) const
{
	const hrt_abstime estimated_position_sample_timestamp = reception_timestamp > _parser_state.report_output_delay_us ?
			reception_timestamp - _parser_state.report_output_delay_us : reception_timestamp;
	const bool reuse_bestnav_epoch = report.source == rtk_gps_s::SOURCE_BESTNAVA
					 && _parser_state.report_reuses_bestnav_epoch && _bestnav_report.timestamp_sample != 0;
	// 同一 GNSS 历元的质量提升不是新物理样本；沿用第一次接收该历元时建立的 HRT 映射。
	const hrt_abstime position_sample_timestamp = reuse_bestnav_epoch ? _bestnav_report.timestamp_sample :
			estimated_position_sample_timestamp;
	const hrt_abstime velocity_sample_timestamp = position_sample_timestamp > _parser_state.report_velocity_latency_us ?
			position_sample_timestamp - _parser_state.report_velocity_latency_us :
			position_sample_timestamp;
	report.timestamp = reception_timestamp;
	report.timestamp_sample = position_sample_timestamp;
	// 时间戳只描述原始数值对应的物理时刻，不依赖稍后由发布层计算的数据可靠性等级。
	report.timestamp_altitude_sample = std::isfinite(report.altitude_msl_m) ? position_sample_timestamp : 0;
	report.timestamp_velocity_sample = std::isfinite(report.speed_m_s) ? velocity_sample_timestamp : 0;
	report.timestamp_velocity_ne_sample = std::isfinite(report.velocity_ne_m_s[0])
					      && std::isfinite(report.velocity_ne_m_s[1]) ? velocity_sample_timestamp : 0;
	report.timestamp_course_sample = std::isfinite(report.course_rad) ? velocity_sample_timestamp : 0;
	report.timestamp_velocity_down_sample = std::isfinite(report.velocity_down_m_s) ? velocity_sample_timestamp : 0;
}

/**
 * @brief 功能：判断协议缓存是否足够新，可与当前报告融合或阻止回退源发布。
 * @param report 输入参数：已填写接收时间戳的缓存报告。
 * @param now 输入参数：当前报告接收时间，单位 us。
 * @return true 表示报告存在、时间未倒退且接收年龄不超过 250 ms。
 * @usage build_fused_report() 对 RMC/GGA/BESTNAVA 各字段择优前调用。
 */
bool UART::report_is_fresh(const rtk_gps_s &report, hrt_abstime now)
{
	return report.timestamp != 0 && now >= report.timestamp && (now - report.timestamp) <= REPORT_FUSION_MAX_AGE_US;
}

/**
 * @brief 功能：对三种协议缓存的每个字段独立择优，生成 Hydro 使用的唯一状态。
 * @param now 输入参数：触发本次融合的 UART 接收时间，单位 us。
 * @return 输出：每个字段优先选择更高有效性等级；等级相同时按 RMC > GNGGA > BESTNAVA 选择。
 * 即使字段等级为 INVALID，只要数值已解码也会保留原始值和 0 级标志供消费者诊断。
 * @usage cache_and_publish_report() 在任一合法原始帧更新缓存后调用。
 */
rtk_gps_s UART::build_fused_report(hrt_abstime now) const
{
	rtk_gps_s fused_report{};
	fused_report.timestamp = now;
	fused_report.latitude_deg = static_cast<double>(NAN);
	fused_report.longitude_deg = static_cast<double>(NAN);
	fused_report.altitude_msl_m = static_cast<double>(NAN);
	fused_report.speed_m_s = NAN;
	fused_report.velocity_ne_m_s[0] = NAN;
	fused_report.velocity_ne_m_s[1] = NAN;
	fused_report.velocity_down_m_s = NAN;
	fused_report.course_rad = NAN;
	fused_report.latitude_std_m = NAN;
	fused_report.longitude_std_m = NAN;
	fused_report.altitude_std_m = NAN;
	fused_report.position_differential_age_s = NAN;
	fused_report.position_solution_age_s = NAN;
	fused_report.velocity_latency_s = NAN;
	fused_report.velocity_differential_age_s = NAN;
	fused_report.horizontal_speed_std_m_s = NAN;
	fused_report.vertical_speed_std_m_s = NAN;
	fused_report.position_solution_status = rtk_gps_s::SOLUTION_STATUS_UNKNOWN;
	fused_report.position_type = rtk_gps_s::SOLUTION_TYPE_UNKNOWN;
	fused_report.velocity_solution_status = rtk_gps_s::SOLUTION_STATUS_UNKNOWN;
	fused_report.velocity_type = rtk_gps_s::SOLUTION_TYPE_UNKNOWN;
	const rtk_gps_s *candidate_reports[] {&_rmc_report, &_gga_report, &_bestnav_report};
	const bool candidate_fresh[] {
		report_is_fresh(_rmc_report, now),
		report_is_fresh(_gga_report, now),
		report_is_fresh(_bestnav_report, now)
	};
	const rtk_gps_s *position_report{nullptr};
	const rtk_gps_s *altitude_report{nullptr};
	const rtk_gps_s *speed_report{nullptr};
	const rtk_gps_s *velocity_ne_report{nullptr};
	const rtk_gps_s *course_report{nullptr};
	const rtk_gps_s *velocity_down_report{nullptr};
	const rtk_gps_s *fix_report{nullptr};
	uint8_t selected_position_validity{rtk_gps_s::DATA_VALIDITY_INVALID};
	uint8_t selected_altitude_validity{rtk_gps_s::DATA_VALIDITY_INVALID};
	uint8_t selected_speed_validity{rtk_gps_s::DATA_VALIDITY_INVALID};
	uint8_t selected_velocity_ne_validity{rtk_gps_s::DATA_VALIDITY_INVALID};
	uint8_t selected_course_validity{rtk_gps_s::DATA_VALIDITY_INVALID};
	uint8_t selected_velocity_down_validity{rtk_gps_s::DATA_VALIDITY_INVALID};
	uint8_t selected_fix_validity{rtk_gps_s::DATA_VALIDITY_INVALID};

	// 候选顺序固定为 RMC > GNGGA > BESTNAVA；只有更高有效性等级才能替换已选候选，等级相同保持顺序。
	// 等级为 INVALID 但数值可解码的候选也会被保留，使 Hydro 能同时看到原始值和 0 级标志。
	for (size_t index = 0; index < sizeof(candidate_reports) / sizeof(candidate_reports[0]); ++index) {
		if (!candidate_fresh[index]) {
			continue;
		}

		const rtk_gps_s &candidate = *candidate_reports[index];
		const uint8_t position_validity = minimum_validity(candidate.latitude_validity,
						  candidate.longitude_validity);
		const bool position_decoded = std::isfinite(candidate.latitude_deg)
					      || std::isfinite(candidate.longitude_deg);

		if (position_decoded && (position_report == nullptr || position_validity > selected_position_validity)) {
			position_report = &candidate;
			selected_position_validity = position_validity;
		}

		if (std::isfinite(candidate.altitude_msl_m)
		    && (altitude_report == nullptr || candidate.altitude_validity > selected_altitude_validity)) {
			altitude_report = &candidate;
			selected_altitude_validity = candidate.altitude_validity;
		}

		if (std::isfinite(candidate.speed_m_s)
		    && (speed_report == nullptr || candidate.speed_validity > selected_speed_validity)) {
			speed_report = &candidate;
			selected_speed_validity = candidate.speed_validity;
		}

		const uint8_t velocity_ne_validity = minimum_validity(candidate.velocity_n_validity,
						     candidate.velocity_e_validity);

		if (std::isfinite(candidate.velocity_ne_m_s[0]) && std::isfinite(candidate.velocity_ne_m_s[1])
		    && (velocity_ne_report == nullptr || velocity_ne_validity > selected_velocity_ne_validity)) {
			velocity_ne_report = &candidate;
			selected_velocity_ne_validity = velocity_ne_validity;
		}

		if (std::isfinite(candidate.course_rad)
		    && (course_report == nullptr || candidate.course_validity > selected_course_validity)) {
			course_report = &candidate;
			selected_course_validity = candidate.course_validity;
		}

		if (std::isfinite(candidate.velocity_down_m_s)
		    && (velocity_down_report == nullptr
			|| candidate.velocity_down_validity > selected_velocity_down_validity)) {
			velocity_down_report = &candidate;
			selected_velocity_down_validity = candidate.velocity_down_validity;
		}

		if (candidate.fix_type > 0 && (fix_report == nullptr
					       || (candidate.fix_type >= MINIMUM_DIFFERENTIAL_FIX_TYPE
						   && fix_report->fix_type < MINIMUM_DIFFERENTIAL_FIX_TYPE)
					       || (position_validity > selected_fix_validity
						   && ((candidate.fix_type >= MINIMUM_DIFFERENTIAL_FIX_TYPE)
						       == (fix_report->fix_type >= MINIMUM_DIFFERENTIAL_FIX_TYPE))))) {
			fix_report = &candidate;
			selected_fix_validity = position_validity;
		}
	}

	if (position_report != nullptr) {
		fused_report.latitude_deg = position_report->latitude_deg;
		fused_report.longitude_deg = position_report->longitude_deg;
		fused_report.timestamp_sample = position_report->timestamp_sample;
		fused_report.source = position_report->source;
		fused_report.latitude_validity = position_report->latitude_validity;
		fused_report.longitude_validity = position_report->longitude_validity;
		fused_report.latitude_std_m = position_report->latitude_std_m;
		fused_report.longitude_std_m = position_report->longitude_std_m;
		fused_report.position_differential_age_s = position_report->position_differential_age_s;
		fused_report.position_solution_age_s = position_report->position_solution_age_s;
		fused_report.position_solution_status = position_report->position_solution_status;
		fused_report.position_type = position_report->position_type;
		fused_report.position_data_valid = position_report->position_data_valid;
		fused_report.position_valid = selected_position_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	}

	if (altitude_report != nullptr) {
		fused_report.altitude_msl_m = altitude_report->altitude_msl_m;
		fused_report.timestamp_altitude_sample = altitude_report->timestamp_altitude_sample;
		fused_report.altitude_source = altitude_report->source;
		fused_report.altitude_validity = altitude_report->altitude_validity;
		fused_report.altitude_std_m = altitude_report->altitude_std_m;
		fused_report.altitude_valid = selected_altitude_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	}

	if (speed_report != nullptr) {
		fused_report.speed_m_s = speed_report->speed_m_s;
		fused_report.timestamp_velocity_sample = speed_report->timestamp_velocity_sample;
		fused_report.speed_source = speed_report->source;
		fused_report.speed_validity = speed_report->speed_validity;
		fused_report.horizontal_speed_std_m_s = speed_report->horizontal_speed_std_m_s;
		fused_report.velocity_latency_s = speed_report->velocity_latency_s;
		fused_report.velocity_differential_age_s = speed_report->velocity_differential_age_s;
		fused_report.velocity_solution_status = speed_report->velocity_solution_status;
		fused_report.velocity_type = speed_report->velocity_type;
		fused_report.velocity_valid = selected_speed_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	}

	if (velocity_ne_report != nullptr) {
		fused_report.velocity_ne_m_s[0] = velocity_ne_report->velocity_ne_m_s[0];
		fused_report.velocity_ne_m_s[1] = velocity_ne_report->velocity_ne_m_s[1];
		fused_report.timestamp_velocity_ne_sample = velocity_ne_report->timestamp_velocity_ne_sample;
		fused_report.velocity_ne_source = velocity_ne_report->source;
		fused_report.velocity_n_validity = velocity_ne_report->velocity_n_validity;
		fused_report.velocity_e_validity = velocity_ne_report->velocity_e_validity;
		fused_report.velocity_ne_valid = selected_velocity_ne_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	}

	if (course_report != nullptr) {
		fused_report.course_rad = course_report->course_rad;
		fused_report.timestamp_course_sample = course_report->timestamp_course_sample;
		fused_report.course_source = course_report->source;
		fused_report.course_validity = course_report->course_validity;
		fused_report.course_valid = selected_course_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	}

	if (velocity_down_report != nullptr) {
		fused_report.velocity_down_m_s = velocity_down_report->velocity_down_m_s;
		fused_report.timestamp_velocity_down_sample = velocity_down_report->timestamp_velocity_down_sample;
		fused_report.velocity_down_source = velocity_down_report->source;
		fused_report.velocity_down_validity = velocity_down_report->velocity_down_validity;
		fused_report.vertical_speed_std_m_s = velocity_down_report->vertical_speed_std_m_s;
		fused_report.velocity_down_valid = selected_velocity_down_validity > rtk_gps_s::DATA_VALIDITY_INVALID;
	}

	if (fix_report != nullptr) {
		fused_report.fix_type = fix_report->fix_type;
		fused_report.satellites_tracked = fix_report->satellites_tracked;
		fused_report.satellites_used = fix_report->satellites_used;
		fused_report.fix_source = fix_report->source;
		fused_report.extended_solution_status = fix_report->extended_solution_status;
		fused_report.rtk_solution_checked = fix_report->rtk_solution_checked;
	}

	return fused_report;
}

/**
 * @brief 功能：缓存原始协议报告并发布 Hydro 唯一消费的字段组合状态。
 * @param report 输入参数：已标注来源和各分量采样时间的 RMC、GGA 或 BESTNAVA 原始报告。
 * @return 无；任一协议报告到达都立即重新按字段融合并发布。
 * @usage collect() 对每条解析成功的原始报告调用，保证无效高优先级字段不会遮蔽有效低优先级字段。
 */
void UART::cache_and_publish_report(const rtk_gps_s &report)
{
	rtk_gps_s evaluated_report = report;
	evaluate_report_validity(evaluated_report);

	switch (evaluated_report.source) {
	case rtk_gps_s::SOURCE_RMC:
		_rmc_report = evaluated_report;
		break;

	case rtk_gps_s::SOURCE_GGA:
		_gga_report = evaluated_report;
		break;

	case rtk_gps_s::SOURCE_BESTNAVA:
		_bestnav_report = evaluated_report;
		break;

	default:
		perf_count(_comms_errors);
		return;
	}

	_rtk_gps = build_fused_report(evaluated_report.timestamp);
	_rtk_gps_pub.publish(_rtk_gps);
}

void UART::start()
{
	// schedule a cycle to start things (the sensor sends at 100Hz, but we run a bit faster to avoid missing data)
	ScheduleOnInterval(7_ms);
}

void UART::stop()
{
	ScheduleClear();

	if (_fd >= 0) {
		::close(_fd);
		_fd = -1;
	}
}

void UART::Run()
{
	// fds initialized?
	if (_fd < 0) {
		if (open_serial_port() != PX4_OK) {
			update_frame_header_rates(hrt_absolute_time());
			perf_count(_comms_errors);
			return;
		}
	}

	// perform collection
	const int collect_result = collect();
	update_frame_header_rates(hrt_absolute_time());

	if (collect_result == -EAGAIN) {
		// reschedule to grab the missing bits, time to transmit 9 bytes @ 115200 bps
		ScheduleClear();
		ScheduleOnInterval(7_ms, 87 * 9);
		return;

	} else if (collect_result < 0) {
		// 持久 I/O 错误时关闭描述符；下个周期会重新打开并重新应用 termios 配置。
		::close(_fd);
		_fd = -1;
	}
}

void UART::print_info()
{
	// 打印当前打开的串口设备路径，用于核对差分 GPS 实际接入端口。
	printf("Using port '%s'\n", _port);
	// 打印累计输入字节数、完整 NMEA 行数和 NMEA 校验和失败数，用于区分串口无数据与文本损坏。
	printf("Parser input: bytes=%" PRIu64 ", nmea_lines=%" PRIu32 ", nmea_checksum_fail=%" PRIu32 "\n",
	       _parser_state.bytes_seen, _parser_state.nmea_lines_seen, _parser_state.nmea_checksum_failures);
	// 打印识别到的 RMC 帧头数、结构可解码数、校验和正确数以及去重后输出数。
	printf("Parser RMC: headers=%" PRIu32 ", rmc=%" PRIu32 "/%" PRIu32
	       " (decoded/checksum_ok), reports=%" PRIu32 "\n",
	       _parser_state.rmc_headers_seen, _parser_state.decoded_rmc_sentences, _parser_state.rmc_sentences_seen,
	       _parser_state.rmc_reports_emitted);
	// 打印 RMC 的数据有效性问题；这些计数不再表示整帧被拒绝，同一帧也可能增加多个计数。
	printf("Parser RMC data invalid: fields=%" PRIu32 ", utc=%" PRIu32 ", date=%" PRIu32 ", position=%" PRIu32
	       " (status=%" PRIu32 ", lat=%" PRIu32 ", lon=%" PRIu32 "), speed=%" PRIu32
	       ", duplicate=%" PRIu32 "\n",
	       _parser_state.rmc_field_count_failures, _parser_state.rmc_utc_failures, _parser_state.rmc_date_failures,
	       _parser_state.rmc_position_failures, _parser_state.rmc_status_failures,
	       _parser_state.rmc_latitude_failures, _parser_state.rmc_longitude_failures,
	       _parser_state.rmc_speed_failures,
	       _parser_state.rmc_duplicate_epochs);
	// 打印识别到的 GNGGA 帧头数、结构可解码数、校验和正确数以及去重后输出数。
	printf("Parser GNGGA: headers=%" PRIu32 ", gga=%" PRIu32 "/%" PRIu32
	       " (decoded/checksum_ok), reports=%" PRIu32 "\n",
	       _parser_state.gga_headers_seen, _parser_state.decoded_gga_sentences, _parser_state.gga_sentences_seen,
	       _parser_state.gga_reports_emitted);
	// 打印 Unicore ASCII 行、BESTNAVA 帧头、成功解码帧和 CRC32 失败数。
	printf("Parser BESTNAVA: ascii_lines=%" PRIu32 ", headers=%" PRIu32 ", decoded=%" PRIu32
	       ", crc_fail=%" PRIu32 "\n",
	       _parser_state.unicore_ascii_lines_seen, _parser_state.bestnava_headers_seen,
	       _parser_state.decoded_bestnava_sentences, _parser_state.bestnava_crc_failures);
	// 打印 ASCII BESTNAVA 的帧头数和历元去重后的实际解析输出数。
	printf("Parser BESTNAVA reports: headers=%" PRIu32 ", reports=%" PRIu32 "\n",
	       _parser_state.bestnava_headers_seen, _parser_state.bestnav_reports_emitted);
	// 打印 RMC、GNGGA、BESTNAVA 三类协议去重后交给 UART 融合层的报告总数。
	printf("Parser reports total: %" PRIu32 "\n", _parser_state.reports_emitted);
	// 打印一次 collect() 的执行耗时统计。
	perf_print_counter(_sample_perf);
	// 打印串口 read/ioctl 等通信错误累计数。
	perf_print_counter(_comms_errors);
}

/**
 * @brief 功能：打印最近发布的差分 GPS 数值、字段来源、有效性、fix 等级和协议缓存状态。
 * @param 无。
 * @return 无；诊断信息写入 PX4 shell。
 * @usage 用户执行 `uart print_my_info` 时调用，不会在周期接收路径持续打印。
 */
void UART::mx_print_info()
{
	print_frame_header_rates();
	// 打印 ASCII BESTNAVA 的解码数、帧头数和 CRC32 失败数。
	printf("BESTNAVA parser: decoded=%" PRIu32 ", headers=%" PRIu32 ", crc_fail=%" PRIu32 "\n",
	       _parser_state.decoded_bestnava_sentences, _parser_state.bestnava_headers_seen,
	       _parser_state.bestnava_crc_failures);
	// 先复制报告、再读取当前时间，避免打印期间工作队列写入更晚时间戳而被误判为 stale。
	const rtk_gps_s fused_report = _rtk_gps;
	const rtk_gps_s bestnav_report = _bestnav_report;
	const hrt_abstime now = hrt_absolute_time();

	if (fused_report.timestamp == 0) {
		// 打印无发布状态：尚无 CRC 和结构均合法的 BESTNAVA 报告进入发布层。
		printf("No parsed BESTNAVA report has been published yet.\n");
		return;
	}

	const bool differential_solution = fused_report.position_valid
					   && fused_report.fix_type >= MINIMUM_DIFFERENTIAL_FIX_TYPE;
	const bool bestnav_fresh = report_is_fresh(bestnav_report, now);
	const uint64_t report_age_us = now >= fused_report.timestamp ? now - fused_report.timestamp : 0;

	// 打印差分解判断、fix_type、跟踪/参与解算卫星数和接收机 RTK 校验位。
	printf("Differential solution: %s, fix_type=%u (%s), satellites_tracked=%u, satellites_used=%u, "
	       "rtk_checked=%s\n",
	       differential_solution ? "YES" : "NO", static_cast<unsigned>(fused_report.fix_type),
	       fix_type_name(fused_report.fix_type), static_cast<unsigned>(fused_report.satellites_tracked),
	       static_cast<unsigned>(fused_report.satellites_used), fused_report.rtk_solution_checked ? "YES" : "NO");
	// 打印 BESTNAVA 缓存是否处于 250 ms 融合时限内，以及最近一次 rtk_gps 发布年龄。
	printf("BESTNAVA cache: %s, report_age=%.1f ms\n", bestnav_fresh ? "fresh" : "stale/missing",
	       static_cast<double>(report_age_us) * 1e-3);
	// 打印四级可靠度的数值含义；Hydro 只接收 MEDIUM(2) 及以上的必需字段。
	printf("Validity levels: 0=INVALID, 1=LOW, 2=MEDIUM, 3=HIGH; Hydro minimum=2\n");
	// 打印 BESTNAVA 位置解原始状态、类型、差分龄期和解龄期；这些元数据由发布层用于分级。
	printf("Position solution: status=%s(%u), type=%s(%u), diff_age=%.3f s, solution_age=%.3f s\n",
	       solution_status_name(fused_report.position_solution_status),
	       static_cast<unsigned>(fused_report.position_solution_status),
	       solution_type_name(fused_report.position_type), static_cast<unsigned>(fused_report.position_type),
	       static_cast<double>(fused_report.position_differential_age_s),
	       static_cast<double>(fused_report.position_solution_age_s));
	// 打印纬度数值、独立有效性等级和纬度标准差。
	printf("Latitude: value=%.12f deg, validity=%u(%s), std=%.3f m\n", fused_report.latitude_deg,
	       static_cast<unsigned>(fused_report.latitude_validity), validity_name(fused_report.latitude_validity),
	       static_cast<double>(fused_report.latitude_std_m));
	// 打印经度数值、独立有效性等级和经度标准差。
	printf("Longitude: value=%.12f deg, validity=%u(%s), std=%.3f m\n", fused_report.longitude_deg,
	       static_cast<unsigned>(fused_report.longitude_validity), validity_name(fused_report.longitude_validity),
	       static_cast<double>(fused_report.longitude_std_m));
	// 打印平均海平面高度数值、独立有效性等级和高度标准差。
	printf("Altitude MSL: value=%.3f m, validity=%u(%s), std=%.3f m\n", fused_report.altitude_msl_m,
	       static_cast<unsigned>(fused_report.altitude_validity), validity_name(fused_report.altitude_validity),
	       static_cast<double>(fused_report.altitude_std_m));
	// 打印 BESTNAVA 速度解原始状态、类型、速度延迟和速度差分龄期。
	printf("Velocity solution: status=%s(%u), type=%s(%u), latency=%.3f s, diff_age=%.3f s\n",
	       solution_status_name(fused_report.velocity_solution_status),
	       static_cast<unsigned>(fused_report.velocity_solution_status),
	       solution_type_name(fused_report.velocity_type), static_cast<unsigned>(fused_report.velocity_type),
	       static_cast<double>(fused_report.velocity_latency_s),
	       static_cast<double>(fused_report.velocity_differential_age_s));
	// 打印水平地速模长、独立有效性等级和水平速度标准差。
	printf("Horizontal speed: value=%.3f m/s, validity=%u(%s), std=%.3f m/s\n",
	       static_cast<double>(fused_report.speed_m_s), static_cast<unsigned>(fused_report.speed_validity),
	       validity_name(fused_report.speed_validity), static_cast<double>(fused_report.horizontal_speed_std_m_s));
	// 打印 North 速度及其独立有效性等级；其标准差与水平地速共用协议字段。
	printf("Velocity North: value=%.3f m/s, validity=%u(%s)\n",
	       static_cast<double>(fused_report.velocity_ne_m_s[0]),
	       static_cast<unsigned>(fused_report.velocity_n_validity),
	       validity_name(fused_report.velocity_n_validity));
	// 打印 East 速度及其独立有效性等级；其标准差与水平地速共用协议字段。
	printf("Velocity East: value=%.3f m/s, validity=%u(%s)\n",
	       static_cast<double>(fused_report.velocity_ne_m_s[1]),
	       static_cast<unsigned>(fused_report.velocity_e_validity),
	       validity_name(fused_report.velocity_e_validity));
	// 打印 NED Down 垂向速度、独立有效性等级和垂向速度标准差。
	printf("Velocity Down: value=%.3f m/s, validity=%u(%s), std=%.3f m/s\n",
	       static_cast<double>(fused_report.velocity_down_m_s),
	       static_cast<unsigned>(fused_report.velocity_down_validity),
	       validity_name(fused_report.velocity_down_validity),
	       static_cast<double>(fused_report.vertical_speed_std_m_s));
	// 打印真北顺时针对地航迹角及其独立有效性等级；速度接近零时该角度会被评为 INVALID。
	printf("Course: value=%.6f rad, validity=%u(%s)\n", static_cast<double>(fused_report.course_rad),
	       static_cast<unsigned>(fused_report.course_validity), validity_name(fused_report.course_validity));
	// 打印各字段对应的 HRT 物理采样时间（us），各来源择优后的时间戳彼此独立。
	// 数值虽被评为 INVALID 但已成功解码时仍保留时间戳；这些不是 printf 执行时间，也不是 GNSS UTC/GPS 周内时间。
	printf("Sample timestamps: position=%" PRIu64 ", altitude=%" PRIu64 ", speed=%" PRIu64
	       ", velocity_NE=%" PRIu64 ", course=%" PRIu64 ", velocity_D=%" PRIu64 " us\n",
	       fused_report.timestamp_sample, fused_report.timestamp_altitude_sample, fused_report.timestamp_velocity_sample,
	       fused_report.timestamp_velocity_ne_sample, fused_report.timestamp_course_sample,
	       fused_report.timestamp_velocity_down_sample);
}
