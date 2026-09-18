/****************************************************************************
 *
 *   Copyright (c) 2017-2019 PX4 Development Team. All rights reserved.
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

#include "uart_parser.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace
{

static constexpr float KNOTS_TO_METRES_PER_SECOND{0.514444444f};
static constexpr float DEGREES_TO_RADIANS{0.017453292519943295f};
static constexpr float PI_RAD{3.14159265358979323846f};
static constexpr float TWO_PI_RAD{2.f * PI_RAD};
static constexpr float STOPPED_SPEED_THRESHOLD_M_S{0.05f};
static constexpr uint32_t MILLISECONDS_PER_GNSS_WEEK{604800000};
static constexpr uint32_t CRC32_REVERSED_POLYNOMIAL{0xEDB88320};
static constexpr double SECONDS_PER_DAY{86400.0};
static constexpr double MILLISECONDS_PER_SECOND{1000.0};
static constexpr double MILLISECONDS_PER_DAY{86400000.0};
static constexpr float MAX_REPRESENTABLE_VELOCITY_LATENCY_S{4000.f};

/**
 * @brief 功能：把一个十六进制 ASCII 字符转换为 0..15。
 *
 * @param character 输入参数：待转换的 ASCII 字符。
 * @param value 输出参数：转换成功时写入半字节数值。
 * @return true 表示字符合法；false 表示不是十六进制字符。
 * @usage NMEA 校验和解析两个字符时调用。
 */
static bool decode_hex_digit(char character, uint8_t &value)
{
	if (character >= '0' && character <= '9') {
		value = static_cast<uint8_t>(character - '0');
		return true;
	}

	if (character >= 'A' && character <= 'F') {
		value = static_cast<uint8_t>(character - 'A' + 10);
		return true;
	}

	if (character >= 'a' && character <= 'f') {
		value = static_cast<uint8_t>(character - 'a' + 10);
		return true;
	}

	return false;
}

/**
 * @brief 功能：验证 NMEA 行中可选的星号校验和。
 *
 * @param sentence 输入参数：以 '$' 开头并已补零的 NMEA 行。
 * @return true 表示无校验和或校验和正确；false 表示格式或异或值错误。
 * @usage 完整行进入字段解析前调用，避免损坏串口数据刷新控制状态。
 */
static bool checksum_valid(const char *sentence)
{
	if (sentence == nullptr || sentence[0] != '$') {
		return false;
	}

	const char *asterisk = std::strchr(sentence, '*');

	if (asterisk == nullptr) {
		return true;
	}

	if (asterisk[1] == '\0' || asterisk[2] == '\0' || asterisk[3] != '\0') {
		// 校验和必须恰好是星号后的两个十六进制字符；短行也不能越过 NMEA 行缓冲区读取。
		return false;
	}

	uint8_t checksum_high{0};
	uint8_t checksum_low{0};

	if (!decode_hex_digit(asterisk[1], checksum_high) || !decode_hex_digit(asterisk[2], checksum_low)) {
		return false;
	}

	uint8_t calculated{0};

	for (const char *cursor = sentence + 1; cursor < asterisk; ++cursor) {
		calculated ^= static_cast<uint8_t>(*cursor);
	}

	return calculated == static_cast<uint8_t>((checksum_high << 4) | checksum_low);
}

/**
 * @brief 功能：在校验和完成后删除 NMEA 行中的 ASCII 空格。
 *
 * @param sentence 输入输出参数：已经按原始字节通过 NMEA 校验和的可写字符串。
 * @return 无；所有普通空格被原地删除，字符串保持零结尾。
 * @usage parse_sentence() 必须先校验原始行，再调用本函数兼容状态和方向字段周围的空格。
 */
static void remove_spaces_after_checksum(char *sentence)
{
	if (sentence == nullptr) {
		return;
	}

	char *write_cursor = sentence;

	for (const char *read_cursor = sentence; *read_cursor != '\0'; ++read_cursor) {
		if (*read_cursor != ' ') {
			*write_cursor++ = *read_cursor;
		}
	}

	*write_cursor = '\0';
}

/**
 * @brief 功能：在尚未拆字段的 NMEA 行中严格识别指定三字符消息类型。
 *
 * @param sentence 输入参数：以 '$' 开始的完整 NMEA 行。
 * @param message_type 输入参数：三个字符的消息类型，例如 "RMC" 或 "GGA"。
 * @return true 表示帧头为 `$ttXXX,` 或兼容的短格式 `$XXX,`；false 表示不匹配。
 * @usage parse_sentence() 在校验和判断之前统计各帧头的实际接收次数。
 */
static bool nmea_identifier_matches(const char *sentence, const char *message_type)
{
	if (sentence == nullptr || message_type == nullptr || sentence[0] != '$' || std::strlen(message_type) != 3) {
		return false;
	}

	const char *comma = std::strchr(sentence, ',');

	if (comma == nullptr) {
		return false;
	}

	const size_t identifier_length = static_cast<size_t>(comma - sentence);
	const bool standard_identifier = identifier_length == 6
					 && std::strncmp(sentence + 3, message_type, 3) == 0;
	const bool short_identifier = identifier_length == 4
				      && std::strncmp(sentence + 1, message_type, 3) == 0;
	return standard_identifier || short_identifier;
}

/**
 * @brief 功能：原地拆分 NMEA 逗号字段，并保留空字段的位置。
 *
 * @param sentence 输入输出参数：完整 NMEA 行；逗号和星号会被替换为字符串结束符。
 * @param fields 输出参数：依次指向每个字段首字符的指针数组。
 * @param max_fields 输入参数：fields 数组容量。
 * @return 实际得到的字段数量。
 * @usage 校验和通过后由 RMC 分发函数调用。
 */
static size_t split_fields(char *sentence, char **fields, size_t max_fields)
{
	if (sentence == nullptr || fields == nullptr || max_fields == 0) {
		return 0;
	}

	size_t field_count{1};
	fields[0] = sentence;

	for (char *cursor = sentence; *cursor != '\0'; ++cursor) {
		if (*cursor == '*') {
			*cursor = '\0';
			break;
		}

		if (*cursor == ',') {
			*cursor = '\0';

			if (field_count < max_fields) {
				fields[field_count++] = cursor + 1;
			}
		}
	}

	return field_count;
}

/**
 * @brief 功能：严格解析有限 double 字段。
 *
 * @param field 输入参数：以零结尾的数字字段。
 * @param value 输出参数：成功时写入解析值。
 * @return true 表示整个字段均为合法有限数字；false 表示空字段、尾随字符或非有限值。
 * @usage 经纬度、高度和 UTC 字段进入物理计算前调用。
 */
static bool parse_double(const char *field, double &value)
{
	if (field == nullptr || field[0] == '\0') {
		return false;
	}

	char *end{nullptr};
	const double parsed = std::strtod(field, &end);

	if (end == field || *end != '\0' || !std::isfinite(parsed)) {
		return false;
	}

	value = parsed;
	return true;
}

/**
 * @brief 功能：严格解析有限 float 字段。
 *
 * @param field 输入参数：以零结尾的数字字段。
 * @param value 输出参数：成功时写入解析值。
 * @return true 表示整个字段均为合法有限数字；false 表示空字段、尾随字符或非有限值。
 * @usage RMC 地速/航迹角、GGA 数值字段和 BESTNAVA 速度 latency 字段解析时调用。
 */
static bool parse_float(const char *field, float &value)
{
	double parsed{0.0};

	if (!parse_double(field, parsed)) {
		return false;
	}

	value = static_cast<float>(parsed);
	return std::isfinite(value);
}

/**
 * @brief 功能：严格解析一个十进制 uint8 字段。
 *
 * @param field 输入参数：只允许包含十进制数字的零结尾字符串。
 * @param value 输出参数：成功时写入 0..255 的数值。
 * @return true 表示字段非空、无符号且没有溢出；false 表示格式或范围非法。
 * @usage GGA 的定位质量和在用卫星数字段解析时调用。
 */
static bool parse_uint8(const char *field, uint8_t &value)
{
	if (field == nullptr || field[0] == '\0') {
		return false;
	}

	unsigned parsed{0};

	for (const char *cursor = field; *cursor != '\0'; ++cursor) {
		if (*cursor < '0' || *cursor > '9') {
			return false;
		}

		parsed = parsed * 10U + static_cast<unsigned>(*cursor - '0');

		if (parsed > UINT8_MAX) {
			return false;
		}
	}

	value = static_cast<uint8_t>(parsed);
	return true;
}

/**
 * @brief 功能：严格解析一个十进制 uint32 字段。
 *
 * @param field 输入参数：只允许包含十进制数字的零结尾字符串。
 * @param value 输出参数：成功时写入 0..UINT32_MAX 的数值。
 * @return true 表示字段非空、无符号且没有溢出；false 表示格式或范围非法。
 * @usage BESTNAVA ASCII 头部的周数、周内毫秒和输出延迟字段解析时调用。
 */
static bool parse_uint32(const char *field, uint32_t &value)
{
	if (field == nullptr || field[0] == '\0') {
		return false;
	}

	uint64_t parsed{0};

	for (const char *cursor = field; *cursor != '\0'; ++cursor) {
		if (*cursor < '0' || *cursor > '9') {
			return false;
		}

		parsed = parsed * 10U + static_cast<unsigned>(*cursor - '0');

		if (parsed > UINT32_MAX) {
			return false;
		}
	}

	value = static_cast<uint32_t>(parsed);
	return true;
}

/**
 * @brief 功能：严格解析恰好 8 个十六进制字符表示的 uint32。
 *
 * @param field 输入参数：8 个十六进制字符及其字符串结束符。
 * @param value 输出参数：成功时写入解码后的 32 位整数。
 * @return true 表示长度和所有字符均合法；false 表示 CRC 文本格式错误。
 * @usage BESTNAVA 星号后的 ASCII CRC32 字段解析时调用。
 */
static bool parse_hex_uint32(const char *field, uint32_t &value)
{
	if (field == nullptr || std::strlen(field) != 8) {
		return false;
	}

	uint32_t parsed{0};

	for (size_t index = 0; index < 8; ++index) {
		uint8_t nibble{0};

		if (!decode_hex_digit(field[index], nibble)) {
			return false;
		}

		parsed = (parsed << 4) | nibble;
	}

	value = parsed;
	return true;
}

/**
 * @brief 功能：严格解析 BESTNAVA 扩展解状态使用的 1 至 2 位十六进制 uint8。
 *
 * @param field 输入参数：不带 `0x` 前缀的 1 至 2 个十六进制字符。
 * @param value 输出参数：成功时写入解码后的 8 位状态掩码。
 * @return true 表示长度和所有字符均合法；false 表示空字段、超长或含非十六进制字符。
 * @usage parse_bestnava() 解码表 7-85 的 ext sol stat；不能复用要求恰好 8 位的 CRC 字段解析。
 */
static bool parse_hex_uint8(const char *field, uint8_t &value)
{
	if (field == nullptr) {
		return false;
	}

	const size_t length = std::strlen(field);

	if (length == 0 || length > 2) {
		return false;
	}

	uint8_t parsed{0};

	for (size_t index = 0; index < length; ++index) {
		uint8_t nibble{0};

		if (!decode_hex_digit(field[index], nibble)) {
			return false;
		}

		parsed = static_cast<uint8_t>((parsed << 4) | nibble);
	}

	value = parsed;
	return true;
}

/**
 * @brief 功能：把 NMEA ddmm.mmmm/dddmm.mmmm 坐标转换为带符号十进制度。
 *
 * @param coordinate_field 输入参数：NMEA 坐标数字字段。
 * @param hemisphere 输入参数：纬度为 N/S，经度为 E/W。
 * @param is_latitude 输入参数：true 按纬度范围校验，false 按经度范围校验。
 * @param degrees 输出参数：转换后的 WGS84 十进制度。
 * @return true 表示数字、分值、方向和范围均合法。
 * @usage RMC 位置字段解析时调用。
 */
static bool coordinate_to_degrees(const char *coordinate_field, char hemisphere, bool is_latitude, double &degrees)
{
	double coordinate{0.0};

	if (!parse_double(coordinate_field, coordinate) || coordinate < 0.0) {
		return false;
	}

	const double whole_degrees = std::floor(coordinate / 100.0);
	const double minutes = coordinate - whole_degrees * 100.0;
	const double maximum_degrees = is_latitude ? 90.0 : 180.0;
	const bool hemisphere_valid = is_latitude ? (hemisphere == 'N' || hemisphere == 'S') :
				      (hemisphere == 'E' || hemisphere == 'W');

	if (!hemisphere_valid || minutes < 0.0 || minutes >= 60.0 || whole_degrees > maximum_degrees) {
		return false;
	}

	degrees = whole_degrees + minutes / 60.0;

	if (hemisphere == 'S' || hemisphere == 'W') {
		degrees = -degrees;
	}

	return std::fabs(degrees) <= maximum_degrees;
}

/**
 * @brief 功能：把 NMEA hhmmss.s UTC 数字转换为日内秒。
 *
 * @param field 输入参数：UTC 时间字段。
 * @param seconds_of_day 输出参数：范围 [0,86400) 的秒值。
 * @return true 表示小时、分钟和秒均在合法范围内。
 * @usage 解析 RMC 历元并生成跨午夜去重键时调用。
 */
static bool utc_to_seconds(const char *field, double &seconds_of_day)
{
	double utc{0.0};

	if (!parse_double(field, utc) || utc < 0.0) {
		return false;
	}

	const int hours = static_cast<int>(utc / 10000.0);
	const double after_hours = utc - static_cast<double>(hours) * 10000.0;
	const int minutes = static_cast<int>(after_hours / 100.0);
	const double seconds = after_hours - static_cast<double>(minutes) * 100.0;

	if (hours > 23 || minutes > 59 || seconds < 0.0 || seconds >= 60.0) {
		return false;
	}

	seconds_of_day = static_cast<double>(hours * 3600 + minutes * 60) + seconds;
	return true;
}

/**
 * @brief 功能：校验 RMC 的 ddmmyy 日期并生成可按时间排序的 YYYYMMDD 键。
 *
 * @param field 输入参数：RMC UTC 日期字段，必须恰好包含 6 个十进制字符。
 * @param date_key 输出参数：成功时写入 YYYYMMDD 日期键。
 * @return true 表示日期在公历中有效；false 表示格式、月份或日数非法。
 * @usage 与 RMC 日内时间共同组成跨午夜不重复的 NMEA 物理历元键。
 */
static bool parse_rmc_date(const char *field, uint32_t &date_key)
{
	if (field == nullptr || std::strlen(field) != 6) {
		return false;
	}

	for (size_t index = 0; index < 6; ++index) {
		if (field[index] < '0' || field[index] > '9') {
			return false;
		}
	}

	const unsigned day = static_cast<unsigned>((field[0] - '0') * 10 + (field[1] - '0'));
	const unsigned month = static_cast<unsigned>((field[2] - '0') * 10 + (field[3] - '0'));
	const unsigned two_digit_year = static_cast<unsigned>((field[4] - '0') * 10 + (field[5] - '0'));
	const unsigned year = two_digit_year >= 80 ? 1900U + two_digit_year : 2000U + two_digit_year;
	static constexpr uint8_t DAYS_PER_MONTH[12] {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};

	if (month == 0 || month > 12) {
		return false;
	}

	unsigned maximum_day = DAYS_PER_MONTH[month - 1];
	const bool leap_year = ((year % 4U) == 0U && (year % 100U) != 0U) || (year % 400U) == 0U;

	if (month == 2 && leap_year) {
		maximum_day = 29;
	}

	if (day == 0 || day > maximum_day) {
		return false;
	}

	date_key = year * 10000U + month * 100U + day;
	return true;
}

/**
 * @brief 功能：把已校验的 UTC 日内秒转换为毫秒历元键。
 *
 * @param seconds_of_day 输入参数：范围 [0, 86400) 的 UTC 日内秒。
 * @param milliseconds_of_day 输出参数：向下量化后的 UTC 日内毫秒。
 * @return true 表示输入和结果均处于合法日内范围。
 * @usage RMC 去重使用整数键，避免直接比较浮点 UTC 字段。
 */
static bool utc_to_milliseconds_of_day(double seconds_of_day, uint32_t &milliseconds_of_day)
{
	if (!std::isfinite(seconds_of_day) || seconds_of_day < 0.0 || seconds_of_day >= SECONDS_PER_DAY) {
		return false;
	}

	// 向下量化可避免 23:59:59.9999 被四舍五入到下一天，却仍携带前一天日期。
	const double quantized_milliseconds = std::floor(seconds_of_day * MILLISECONDS_PER_SECOND);

	if (quantized_milliseconds < 0.0 || quantized_milliseconds >= MILLISECONDS_PER_DAY) {
		return false;
	}

	milliseconds_of_day = static_cast<uint32_t>(quantized_milliseconds);
	return true;
}

/**
 * @brief 功能：计算 Unicore 文档规定的初值为 0、无末尾取反的 32 位 CRC。
 *
 * @param data 输入参数：待校验的二进制头和载荷。
 * @param length 输入参数：data 的字节数，不包含帧尾 CRC 本身。
 * @return 输出：可与帧尾小端 CRC 直接比较的 32 位值。
 * @usage BESTNAVA 字段解析前调用，损坏帧不得刷新 uORB 状态。
 */
static uint32_t calculate_unicore_crc32(const uint8_t *data, size_t length)
{
	uint32_t crc{0};

	for (size_t byte_index = 0; byte_index < length; ++byte_index) {
		crc ^= data[byte_index];

		for (unsigned bit_index = 0; bit_index < 8; ++bit_index) {
			crc = (crc & 1U) ? ((crc >> 1) ^ CRC32_REVERSED_POLYNOMIAL) : (crc >> 1);
		}
	}

	return crc;
}

/**
 * @brief 功能：识别文档定义的 ASCII BESTNAVA 消息头。
 *
 * @param sentence 输入参数：以 '#' 开始并已补零的 Unicore ASCII 行。
 * @return true 表示行以精确的 `#BESTNAVA,` 开始；false 表示其他 Unicore ASCII 消息。
 * @usage ASCII 行完成后先统计 BESTNAVA 帧头，再执行 CRC 和字段解析。
 */
static bool bestnava_identifier_matches(const char *sentence)
{
	static constexpr char BESTNAVA_PREFIX[] {"#BESTNAVA,"};
	return sentence != nullptr
	       && std::strncmp(sentence, BESTNAVA_PREFIX, sizeof(BESTNAVA_PREFIX) - 1) == 0;
}

/**
 * @brief 功能：按文档校验 BESTNAVA 的 8 位 ASCII CRC32。
 *
 * @param sentence 输入参数：从 '#' 到 8 位 CRC、但不含 CR/LF 的完整 BESTNAVA 行。
 * @return true 表示星号后的 CRC 合法且等于对 `#` 后至 `*` 前所有字节计算的 Unicore CRC32。
 * @usage BESTNAVA 字段拆分前调用；CRC 计算不得删除或改写原始行中的空格。
 */
static bool bestnava_crc_valid(const char *sentence)
{
	if (!bestnava_identifier_matches(sentence)) {
		return false;
	}

	const char *asterisk = std::strrchr(sentence, '*');

	if (asterisk == nullptr) {
		return false;
	}

	uint32_t received_crc{0};

	if (!parse_hex_uint32(asterisk + 1, received_crc)) {
		return false;
	}

	const uint8_t *crc_data = reinterpret_cast<const uint8_t *>(sentence + 1);
	const size_t crc_length = static_cast<size_t>(asterisk - (sentence + 1));
	return calculate_unicore_crc32(crc_data, crc_length) == received_crc;
}

/**
 * @brief 功能：把 BESTNAVA 表 0-5 的位置或速度解状态文本转换为协议数值。
 *
 * @param solution_status 输入参数：BESTNAVA 的 p-sol status 或 V-sol status 文本。
 * @return 输出：rtk_gps_s::SOLUTION_STATUS_*；未知文本返回 SOLUTION_STATUS_UNKNOWN。
 * @usage parse_bestnava() 只记录接收机原始状态，解析层不据此拒绝 CRC 合法帧。
 */
static uint8_t bestnav_solution_status_from_name(const char *solution_status)
{
	if (solution_status == nullptr) {
		return rtk_gps_s::SOLUTION_STATUS_UNKNOWN;
	}

	if (std::strcmp(solution_status, "SOL_COMPUTED") == 0) {
		return rtk_gps_s::SOLUTION_STATUS_COMPUTED;
	}

	if (std::strcmp(solution_status, "INSUFFICIENT_OBS") == 0) {
		return rtk_gps_s::SOLUTION_STATUS_INSUFFICIENT_OBS;
	}

	if (std::strcmp(solution_status, "NO_CONVERGENCE") == 0) {
		return rtk_gps_s::SOLUTION_STATUS_NO_CONVERGENCE;
	}

	if (std::strcmp(solution_status, "COV_TRACE") == 0) {
		return rtk_gps_s::SOLUTION_STATUS_COV_TRACE;
	}

	return rtk_gps_s::SOLUTION_STATUS_UNKNOWN;
}

/**
 * @brief 功能：把 BESTNAVA 表 0-4 的位置或速度类型文本转换为协议数值。
 *
 * @param solution_type 输入参数：BESTNAVA 的 pos type 或 vel type 文本。
 * @return 输出：rtk_gps_s::SOLUTION_TYPE_*；未知文本返回 SOLUTION_TYPE_UNKNOWN。
 * @usage parse_bestnava() 仅保存接收机原始类型，不据此拒绝 CRC 合法帧。
 */
static uint8_t bestnav_solution_type_from_name(const char *solution_type)
{
	struct SolutionTypeMapping {
		const char *name; ///< 协议中的 ASCII 类型名称。
		uint8_t value; ///< 表 0-4 对应的数值枚举。
	};

	static constexpr SolutionTypeMapping mappings[] {
		{"NONE", rtk_gps_s::SOLUTION_TYPE_NONE},
		{"FIXEDPOS", rtk_gps_s::SOLUTION_TYPE_FIXEDPOS},
		{"FIXEDHEIGHT", rtk_gps_s::SOLUTION_TYPE_FIXEDHEIGHT},
		{"DOPPLER_VELOCITY", rtk_gps_s::SOLUTION_TYPE_DOPPLER_VELOCITY},
		{"SINGLE", rtk_gps_s::SOLUTION_TYPE_SINGLE},
		{"PSRDIFF", rtk_gps_s::SOLUTION_TYPE_PSRDIFF},
		{"SBAS", rtk_gps_s::SOLUTION_TYPE_SBAS},
		{"L1_FLOAT", rtk_gps_s::SOLUTION_TYPE_L1_FLOAT},
		{"IONOFREE_FLOAT", rtk_gps_s::SOLUTION_TYPE_IONOFREE_FLOAT},
		{"NARROW_FLOAT", rtk_gps_s::SOLUTION_TYPE_NARROW_FLOAT},
		{"L1_INT", rtk_gps_s::SOLUTION_TYPE_L1_INT},
		{"WIDE_INT", rtk_gps_s::SOLUTION_TYPE_WIDE_INT},
		{"NARROW_INT", rtk_gps_s::SOLUTION_TYPE_NARROW_INT},
		{"INS", rtk_gps_s::SOLUTION_TYPE_INS},
		{"INS_PSRSP", rtk_gps_s::SOLUTION_TYPE_INS_PSRSP},
		{"INS_PSRDIFF", rtk_gps_s::SOLUTION_TYPE_INS_PSRDIFF},
		{"INS_RTKFLOAT", rtk_gps_s::SOLUTION_TYPE_INS_RTKFLOAT},
		{"INS_RTKFIXED", rtk_gps_s::SOLUTION_TYPE_INS_RTKFIXED},
		{"PPP_CONVERGING", rtk_gps_s::SOLUTION_TYPE_PPP_CONVERGING},
		{"PPP", rtk_gps_s::SOLUTION_TYPE_PPP},
	};

	if (solution_type != nullptr) {
		for (const SolutionTypeMapping &mapping : mappings) {
			if (std::strcmp(solution_type, mapping.name) == 0) {
				return mapping.value;
			}
		}
	}

	return rtk_gps_s::SOLUTION_TYPE_UNKNOWN;
}

/**
 * @brief 功能：把 BESTNAVA 原始位置类型分类为 PX4 fix_type。
 *
 * @param position_type 输入参数：rtk_gps_s::SOLUTION_TYPE_* 协议枚举。
 * @return 输出：0 无可识别定位，3 普通定位，4 DGPS，5 RTK float，6 RTK fixed。
 * @usage parse_bestnava() 填写公开的 fix_type；解状态是否可用由 UART 发布层另行判断。
 */
static uint8_t bestnav_position_type_to_fix_type(uint8_t position_type)
{
	switch (position_type) {
	case rtk_gps_s::SOLUTION_TYPE_PSRDIFF:
	case rtk_gps_s::SOLUTION_TYPE_INS_PSRDIFF:
		return 4;

	case rtk_gps_s::SOLUTION_TYPE_L1_FLOAT:
	case rtk_gps_s::SOLUTION_TYPE_IONOFREE_FLOAT:
	case rtk_gps_s::SOLUTION_TYPE_NARROW_FLOAT:
	case rtk_gps_s::SOLUTION_TYPE_INS_RTKFLOAT:
		return 5;

	case rtk_gps_s::SOLUTION_TYPE_L1_INT:
	case rtk_gps_s::SOLUTION_TYPE_WIDE_INT:
	case rtk_gps_s::SOLUTION_TYPE_NARROW_INT:
	case rtk_gps_s::SOLUTION_TYPE_INS_RTKFIXED:
		return 6;

	case rtk_gps_s::SOLUTION_TYPE_FIXEDPOS:
	case rtk_gps_s::SOLUTION_TYPE_SINGLE:
	case rtk_gps_s::SOLUTION_TYPE_SBAS:
	case rtk_gps_s::SOLUTION_TYPE_INS:
	case rtk_gps_s::SOLUTION_TYPE_INS_PSRSP:
	case rtk_gps_s::SOLUTION_TYPE_PPP_CONVERGING:
	case rtk_gps_s::SOLUTION_TYPE_PPP:
		return 3;

	default:
		return 0;
	}
}

/**
 * @brief 功能：把 NMEA GGA quality 映射为 PX4 fix_type。
 *
 * @param quality 输入参数：GGA 第 7 字段的定位质量枚举。
 * @return 输出：PX4 fix 类型；无效、手动输入、模拟器或未知类型返回 0。
 * @usage parse_gga() 生成控制器统一使用的差分/RTK fix 等级时调用。
 */
static uint8_t gga_quality_to_fix_type(uint8_t quality)
{
	switch (quality) {
	case 2: // 差分定位。
		return 4;

	case 5: // RTK Float。
		return 5;

	case 4: // RTK Int/Fixed。
		return 6;

	case 1: // 单点定位。
	case 3: // GPS PPS 模式。
	case 6: // 惯导模式（NMEA 4.10）。
		return 3;

	default:
		return 0;
	}
}

/**
 * @brief 功能：对已解码的 BESTNAVA 报告执行历元去重并写回解析器状态。
 *
 * @param next 输入参数：由 BESTNAVA 字段生成的候选报告。
 * @param time_ref 输入参数：接收机时间系统编码；ASCII GPS/BDS 分别映射为 0/1。
 * @param week 输入参数：GNSS 时间周。
 * @param milliseconds 输入参数：GNSS 周内毫秒。
 * @param epoch_valid 输入参数：周数和周内毫秒是否可用于排序。
 * @param output_delay_us 输入参数：接收机数据输出延迟，单位 us。
 * @param velocity_latency_us 输入参数：速度相对消息历元的附加延迟，单位 us。
 * @param state 输入输出参数：最近 BESTNAVA 历元和报告计数。
 * @param report 输出参数：无条件写入本条 CRC 与结构合法的 BESTNAVA 解码结果。
 * @return 恒为 true，表示该合法帧可以交给 UART 发布层评估有效性。
 * @usage ASCII BESTNAVA 完成 CRC、结构和字段解码后调用；不得按解质量丢帧。
 */
static bool finalize_bestnav_report(const rtk_gps_s &next, uint8_t time_ref, uint16_t week, uint32_t milliseconds,
				    bool epoch_valid, uint32_t output_delay_us, uint32_t velocity_latency_us,
				    RtkGpsParserState *state, rtk_gps_s *report)
{
	const bool same_epoch = epoch_valid && state->last_bestnav_epoch_valid
				&& time_ref == state->last_bestnav_time_ref
				&& week == state->last_bestnav_week && milliseconds == state->last_bestnav_ms;

	*report = next;

	if (epoch_valid) {
		state->last_bestnav_time_ref = time_ref;
		state->last_bestnav_week = week;
		state->last_bestnav_ms = milliseconds;
		state->last_bestnav_epoch_valid = true;
	}

	state->report_output_delay_us = output_delay_us;
	state->report_velocity_latency_us = velocity_latency_us;
	state->report_reuses_bestnav_epoch = same_epoch;
	++state->bestnav_reports_emitted;
	++state->reports_emitted;
	return true;
}

/**
 * @brief 功能：按文档表 7-50 和表 7-85 校验并解码 ASCII BESTNAVA。
 *
 * @param sentence 输入输出参数：`#BESTNAVA,...;...*xxxxxxxx` 完整行；CRC 通过后原地拆字段。
 * @param state 输入输出参数：保存 CRC 统计、解码帧计数和 BESTNAVA 历元状态。
 * @param report 输出参数：写入可解码数值和原始质量字段；有效性等级留给 UART 发布层填写。
 * @return true 表示帧头、CRC 和字段结构合法；false 表示帧头、CRC 或字段结构非法。
 * @usage ASCII 收集状态机遇到 BESTNAVA 行结束符时调用。
 */
static bool parse_bestnava(char *sentence, RtkGpsParserState *state, rtk_gps_s *report)
{
	if (sentence == nullptr || state == nullptr || report == nullptr || !bestnava_identifier_matches(sentence)) {
		return false;
	}

	++state->bestnava_headers_seen;

	if (!bestnava_crc_valid(sentence)) {
		++state->bestnava_crc_failures;
		return false;
	}

	char *asterisk = std::strrchr(sentence, '*');
	char *semicolon = std::strchr(sentence, ';');

	if (asterisk == nullptr || semicolon == nullptr || semicolon >= asterisk) {
		return false;
	}

	*asterisk = '\0';
	*semicolon = '\0';
	static constexpr size_t MAX_HEADER_FIELDS{12};
	static constexpr size_t MAX_DATA_FIELDS{32};
	char *header_fields[MAX_HEADER_FIELDS] {};
	char *data_fields[MAX_DATA_FIELDS] {};
	const size_t header_field_count = split_fields(sentence, header_fields, MAX_HEADER_FIELDS);
	const size_t data_field_count = split_fields(semicolon + 1, data_fields, MAX_DATA_FIELDS);

	// 表 7-50 给出 10 个头字段；表 7-85 的 CRC 前有 30 个数据字段。
	if (header_field_count < 10 || data_field_count < 30
	    || std::strcmp(header_fields[0], "#BESTNAVA") != 0) {
		return false;
	}

	uint32_t week_u32{0};
	uint32_t milliseconds{0};
	uint32_t output_delay_ms{0};
	const bool epoch_fields_valid = parse_uint32(header_fields[4], week_u32) && week_u32 <= UINT16_MAX
					&& parse_uint32(header_fields[5], milliseconds)
					&& milliseconds < MILLISECONDS_PER_GNSS_WEEK;
	const bool output_delay_valid = parse_uint32(header_fields[9], output_delay_ms)
					&& output_delay_ms <= UINT32_MAX / 1000U;
	const uint16_t week = epoch_fields_valid ? static_cast<uint16_t>(week_u32) : 0U;
	const bool epoch_valid = week > 0;
	// 文档表 7-50 当前定义 GPST/BDST；该编码仅用于标识重复历元，不参与数据有效性判断。
	const uint8_t time_ref = std::strcmp(header_fields[2], "BDS") == 0 ? 1U : 0U;
	const uint8_t position_solution_status = bestnav_solution_status_from_name(data_fields[0]);
	const uint8_t position_type = bestnav_solution_type_from_name(data_fields[1]);
	const uint8_t fix_type = bestnav_position_type_to_fix_type(position_type);
	double latitude_deg{NAN};
	double longitude_deg{NAN};
	double altitude_m{NAN};
	const bool latitude_decoded = parse_double(data_fields[2], latitude_deg);
	const bool longitude_decoded = parse_double(data_fields[3], longitude_deg);
	const bool altitude_decoded = parse_double(data_fields[4], altitude_m);
	float latitude_std_m{NAN};
	float longitude_std_m{NAN};
	float altitude_std_m{NAN};
	float position_differential_age_s{NAN};
	float position_solution_age_s{NAN};
	(void)parse_float(data_fields[7], latitude_std_m);
	(void)parse_float(data_fields[8], longitude_std_m);
	(void)parse_float(data_fields[9], altitude_std_m);
	(void)parse_float(data_fields[11], position_differential_age_s);
	(void)parse_float(data_fields[12], position_solution_age_s);
	uint8_t satellites_tracked{0};
	uint8_t satellites_used{0};
	(void)parse_uint8(data_fields[13], satellites_tracked);
	(void)parse_uint8(data_fields[14], satellites_used);
	uint8_t extended_solution_status{0};
	const bool extended_solution_status_decoded = parse_hex_uint8(data_fields[18], extended_solution_status);
	const uint8_t velocity_solution_status = bestnav_solution_status_from_name(data_fields[21]);
	const uint8_t velocity_type = bestnav_solution_type_from_name(data_fields[22]);
	float velocity_latency_s{NAN};
	float velocity_differential_age_s{NAN};
	const bool velocity_latency_decoded = parse_float(data_fields[23], velocity_latency_s);
	(void)parse_float(data_fields[24], velocity_differential_age_s);
	double horizontal_speed_m_s{NAN};
	double course_deg{NAN};
	double vertical_speed_up_m_s{NAN};
	const bool horizontal_speed_decoded = parse_double(data_fields[25], horizontal_speed_m_s);
	const bool course_decoded = parse_double(data_fields[26], course_deg);
	const bool vertical_speed_decoded = parse_double(data_fields[27], vertical_speed_up_m_s);
	float vertical_speed_std_m_s{NAN};
	float horizontal_speed_std_m_s{NAN};
	(void)parse_float(data_fields[28], vertical_speed_std_m_s);
	(void)parse_float(data_fields[29], horizontal_speed_std_m_s);
	const float speed_m_s = horizontal_speed_decoded ? static_cast<float>(horizontal_speed_m_s) : NAN;
	const float velocity_down_m_s = vertical_speed_decoded ? static_cast<float>(-vertical_speed_up_m_s) : NAN;

	rtk_gps_s next{};
	next.source = rtk_gps_s::SOURCE_BESTNAVA;
	next.latitude_deg = latitude_decoded ? latitude_deg : static_cast<double>(NAN);
	next.longitude_deg = longitude_decoded ? longitude_deg : static_cast<double>(NAN);
	next.altitude_msl_m = altitude_decoded ? altitude_m : static_cast<double>(NAN);
	next.speed_m_s = horizontal_speed_decoded ? speed_m_s : NAN;
	next.velocity_down_m_s = vertical_speed_decoded ? velocity_down_m_s : NAN;
	next.course_rad = course_decoded ? static_cast<float>(course_deg) * DEGREES_TO_RADIANS : NAN;

	// 只对协议合法的 0..360 deg 航迹做 [-pi, pi] 归一化；越界原值留给发布层判为无效。
	if (course_decoded && course_deg >= 0.0 && course_deg <= 360.0 && next.course_rad > PI_RAD) {
		next.course_rad -= TWO_PI_RAD;
	}

	if (horizontal_speed_decoded && course_decoded) {
		next.velocity_ne_m_s[0] = speed_m_s * std::cos(next.course_rad);
		next.velocity_ne_m_s[1] = speed_m_s * std::sin(next.course_rad);

	} else {
		next.velocity_ne_m_s[0] = NAN;
		next.velocity_ne_m_s[1] = NAN;
	}

	next.position_solution_status = position_solution_status;
	next.position_type = position_type;
	next.velocity_solution_status = velocity_solution_status;
	next.velocity_type = velocity_type;
	next.fix_type = fix_type;
	next.satellites_tracked = satellites_tracked;
	next.satellites_used = satellites_used;
	next.extended_solution_status = extended_solution_status;
	next.rtk_solution_checked = extended_solution_status_decoded && (extended_solution_status & 1U) != 0;
	next.latitude_std_m = latitude_std_m;
	next.longitude_std_m = longitude_std_m;
	next.altitude_std_m = altitude_std_m;
	next.position_differential_age_s = position_differential_age_s;
	next.position_solution_age_s = position_solution_age_s;
	next.velocity_latency_s = velocity_latency_s;
	next.velocity_differential_age_s = velocity_differential_age_s;
	next.horizontal_speed_std_m_s = horizontal_speed_std_m_s;
	next.vertical_speed_std_m_s = vertical_speed_std_m_s;
	// 所有 DATA_VALIDITY_* 与旧 bool validity 保持零值；UART 发布层会统一评估并填写。
	++state->decoded_bestnava_sentences;
	const uint32_t output_delay_us = output_delay_valid ? output_delay_ms * 1000U : 0U;
	const bool velocity_latency_usable_for_timestamp = velocity_latency_decoded && std::isfinite(velocity_latency_s)
			&& velocity_latency_s >= 0.f && velocity_latency_s <= MAX_REPRESENTABLE_VELOCITY_LATENCY_S;
	const uint32_t velocity_latency_us = velocity_latency_usable_for_timestamp ?
					     static_cast<uint32_t>(velocity_latency_s * 1000000.f + 0.5f) : 0U;
	return finalize_bestnav_report(next, time_ref, week, milliseconds, epoch_valid, output_delay_us,
				       velocity_latency_us, state, report);
}

/**
 * @brief 功能：解析 RMC 位置、地速、航迹和 UTC 历元。
 *
 * @param fields 输入参数：按逗号拆分且保留空项的 RMC 字段数组。
 * @param field_count 输入参数：字段数量。
 * @param state 输入输出参数：记录当前 RMC 各字段失败原因。
 * @param report 输出参数：本次 RMC 对应的经纬度和水平速度状态；RMC 不具备的字段保持无效。
 * @param utc_seconds 输出参数：本次 RMC 的 UTC 日内秒。
 * @param date_key 输出参数：本次 RMC 的 UTC 日期键，格式为 YYYYMMDD。
 * @param milliseconds_of_day 输出参数：本次 RMC 的 UTC 日内毫秒键。
 * @param epoch_valid 输出参数：UTC 和日期都有效、可用于历元排序时为 true。
 * @return true 表示帧字段结构合法且 report 已写入；数据有效性只写入各 validity 字段，不影响返回值。
 * @usage 完整 RMC 行校验通过后调用；解析层接收合法帧，上层再决定是否采用其中的数据。
 */
static bool parse_rmc(char **fields, size_t field_count, RtkGpsParserState *state, rtk_gps_s *report,
		      double &utc_seconds, uint32_t &date_key, uint32_t &milliseconds_of_day, bool &epoch_valid)
{
	if (fields == nullptr || state == nullptr || report == nullptr) {
		return false;
	}

	if (field_count < 10) {
		++state->rmc_field_count_failures;
		return false;
	}

	double latitude_deg{0.0};
	double longitude_deg{0.0};
	float speed_knots{0.f};
	float course_deg{0.f};
	const bool utc_valid = utc_to_seconds(fields[1], utc_seconds)
			       && utc_to_milliseconds_of_day(utc_seconds, milliseconds_of_day);
	const bool date_valid = parse_rmc_date(fields[9], date_key);
	const bool status_valid = fields[2][0] == 'A' && fields[2][1] == '\0';
	const bool latitude_valid = coordinate_to_degrees(fields[3], fields[4][0], true, latitude_deg);
	const bool longitude_valid = coordinate_to_degrees(fields[5], fields[6][0], false, longitude_deg);
	const bool position_data_valid = latitude_valid && longitude_valid;
	const bool position_valid = status_valid && position_data_valid;
	const bool speed_valid = parse_float(fields[7], speed_knots) && speed_knots >= 0.f;
	const float speed_m_s = speed_valid ? speed_knots * KNOTS_TO_METRES_PER_SECOND : NAN;
	const bool course_valid = parse_float(fields[8], course_deg) && course_deg >= 0.f && course_deg <= 360.f;
	const bool stopped_without_course = speed_valid && speed_m_s <= STOPPED_SPEED_THRESHOLD_M_S && !course_valid;
	const bool velocity_ne_valid = speed_valid && (course_valid || stopped_without_course);

	if (!utc_valid) {
		++state->rmc_utc_failures;
	}

	if (!date_valid) {
		++state->rmc_date_failures;
	}

	if (!position_valid) {
		++state->rmc_position_failures;
	}

	if (!status_valid) {
		++state->rmc_status_failures;
	}

	if (!latitude_valid) {
		++state->rmc_latitude_failures;
	}

	if (!longitude_valid) {
		++state->rmc_longitude_failures;
	}

	if (!speed_valid) {
		++state->rmc_speed_failures;
	}

	rtk_gps_s next{};
	next.source = rtk_gps_s::SOURCE_RMC;
	next.latitude_deg = latitude_valid ? latitude_deg : static_cast<double>(NAN);
	next.longitude_deg = longitude_valid ? longitude_deg : static_cast<double>(NAN);
	next.altitude_msl_m = static_cast<double>(NAN);
	next.speed_m_s = speed_valid ? speed_m_s : NAN;
	next.velocity_down_m_s = NAN;
	next.course_rad = course_valid ? course_deg * DEGREES_TO_RADIANS : NAN;

	if (course_valid && next.course_rad > PI_RAD) {
		next.course_rad -= TWO_PI_RAD;
	}

	if (course_valid) {
		next.velocity_ne_m_s[0] = speed_m_s * std::cos(next.course_rad);
		next.velocity_ne_m_s[1] = speed_m_s * std::sin(next.course_rad);

	} else if (stopped_without_course) {
		next.velocity_ne_m_s[0] = 0.f;
		next.velocity_ne_m_s[1] = 0.f;

	} else {
		next.velocity_ne_m_s[0] = NAN;
		next.velocity_ne_m_s[1] = NAN;
	}

	next.fix_type = 0;
	next.satellites_used = 0;
	next.position_data_valid = position_data_valid;
	next.position_valid = position_valid;
	next.altitude_valid = false;
	next.velocity_valid = speed_valid;
	next.velocity_ne_valid = velocity_ne_valid;
	next.course_valid = course_valid;
	next.velocity_down_valid = false;
	*report = next;
	epoch_valid = utc_valid && date_valid;
	return true;
}

/**
 * @brief 功能：解析 NMEA GGA 的位置、MSL 高度、定位质量和卫星数。
 *
 * @param fields 输入参数：按逗号拆分且保留空项的 GGA 字段数组。
 * @param field_count 输入参数：字段数量，至少应包含到高度单位字段。
 * @param report 输出参数：本次 GGA 的可解码数值和有效性；速度字段保持无效。
 * @param milliseconds_of_day 输出参数：由 GGA UTC 生成的日内毫秒历元键。
 * @param epoch_valid 输出参数：UTC 有效、可用于历元去重时为 true。
 * @return true 表示 GGA 字段结构合法且 report 已写入；数据有效性只写入 validity 字段。
 * @usage parse_sentence() 识别 `$--GGA` 后调用；不读取或等待 RMC/BESTNAVA 状态。
 */
static bool parse_gga(char **fields, size_t field_count, rtk_gps_s *report, uint32_t &milliseconds_of_day,
		      bool &epoch_valid)
{
	if (fields == nullptr || report == nullptr || field_count < 11) {
		return false;
	}

	double utc_seconds{0.0};
	double latitude_deg{0.0};
	double longitude_deg{0.0};
	double altitude_msl_m{0.0};
	uint8_t quality{0};
	uint8_t satellites_used{0};
	epoch_valid = utc_to_seconds(fields[1], utc_seconds)
		      && utc_to_milliseconds_of_day(utc_seconds, milliseconds_of_day);
	const bool quality_valid = parse_uint8(fields[6], quality);
	const uint8_t fix_type = quality_valid ? gga_quality_to_fix_type(quality) : 0;
	(void)parse_uint8(fields[7], satellites_used);
	const bool latitude_valid = coordinate_to_degrees(fields[2], fields[3][0], true, latitude_deg);
	const bool longitude_valid = coordinate_to_degrees(fields[4], fields[5][0], false, longitude_deg);
	const bool position_data_valid = latitude_valid && longitude_valid;
	const bool position_valid = epoch_valid && fix_type >= 3 && position_data_valid;
	const bool altitude_data_valid = parse_double(fields[9], altitude_msl_m)
					 && std::strcmp(fields[10], "M") == 0;
	const bool altitude_valid = position_valid && altitude_data_valid;

	rtk_gps_s next{};
	next.source = rtk_gps_s::SOURCE_GGA;
	next.latitude_deg = latitude_valid ? latitude_deg : static_cast<double>(NAN);
	next.longitude_deg = longitude_valid ? longitude_deg : static_cast<double>(NAN);
	next.altitude_msl_m = altitude_data_valid ? altitude_msl_m : static_cast<double>(NAN);
	next.speed_m_s = NAN;
	next.velocity_ne_m_s[0] = NAN;
	next.velocity_ne_m_s[1] = NAN;
	next.velocity_down_m_s = NAN;
	next.course_rad = NAN;
	next.fix_type = fix_type;
	next.satellites_used = satellites_used;
	next.position_data_valid = position_data_valid;
	next.position_valid = position_valid;
	next.altitude_valid = altitude_valid;
	next.velocity_valid = false;
	next.velocity_ne_valid = false;
	next.course_valid = false;
	next.velocity_down_valid = false;
	*report = next;
	return true;
}

/**
 * @brief 功能：校验 NMEA 校验和，并按句头独立解析 RMC 或 GGA 报告。
 *
 * @param sentence 输入输出参数：已补零的完整 NMEA 行，拆字段时会被原地修改。
 * @param state 输入输出参数：RMC/GGA 各自的历元去重状态和解析诊断计数。
 * @param report 输出参数：合法且非重复/倒退的 RMC 或 GGA 帧写入待上层处理状态。
 * @return true 表示得到可交给上层的 NMEA 报告；未知句型、结构/校验非法或历元重复/倒退返回 false。
 * @usage consume_ascii_byte() 收齐一行并补零后调用。
 */
static bool parse_sentence(char *sentence, RtkGpsParserState *state, rtk_gps_s *report)
{
	const bool rmc_identifier = nmea_identifier_matches(sentence, "RMC");
	const bool gga_identifier = nmea_identifier_matches(sentence, "GGA");

	if (rmc_identifier) {
		++state->rmc_headers_seen;
	}

	if (gga_identifier) {
		++state->gga_headers_seen;
	}

	if (!checksum_valid(sentence)) {
		++state->nmea_checksum_failures;
		return false;
	}

	// 空格属于校验覆盖范围，必须保留到 checksum_valid() 完成后才能原地删除。
	remove_spaces_after_checksum(sentence);

	static constexpr size_t MAX_FIELDS{20};
	char *fields[MAX_FIELDS] {};
	const size_t field_count = split_fields(sentence, fields, MAX_FIELDS);

	if (field_count == 0) {
		return false;
	}

	if (!rmc_identifier && !gga_identifier) {
		return false;
	}

	if (gga_identifier) {
		++state->gga_sentences_seen;
		rtk_gps_s gga_report{};
		uint32_t gga_milliseconds_of_day{0};
		bool gga_epoch_valid{false};

		if (!parse_gga(fields, field_count, &gga_report, gga_milliseconds_of_day, gga_epoch_valid)) {
			return false;
		}

		++state->decoded_gga_sentences;
		const uint8_t gga_quality_score = static_cast<uint8_t>((gga_report.fix_type * 4U)
						  + (gga_report.position_data_valid ? 2U : 0U)
						  + (gga_report.altitude_valid ? 1U : 0U));

		if (gga_epoch_valid && state->last_gga_epoch_valid
		    && gga_milliseconds_of_day == state->last_gga_milliseconds_of_day
		    && gga_quality_score <= state->last_gga_quality_score) {
			// GGA 无日期；同 UTC 只允许数据更完整的帧替换，不比较大小以免午夜回绕。
			return false;
		}

		*report = gga_report;

		if (gga_epoch_valid) {
			state->last_gga_milliseconds_of_day = gga_milliseconds_of_day;
			state->last_gga_epoch_valid = true;
			state->last_gga_quality_score = gga_quality_score;
		}

		state->report_output_delay_us = 0;
		state->report_velocity_latency_us = 0;
		state->report_reuses_bestnav_epoch = false;
		++state->gga_reports_emitted;
		++state->reports_emitted;
		return true;
	}

	++state->rmc_sentences_seen;
	rtk_gps_s rmc_report{};
	double rmc_utc_seconds{0.0};
	uint32_t rmc_date_key{0};
	uint32_t rmc_milliseconds_of_day{0};
	bool rmc_epoch_valid{false};

	if (!parse_rmc(fields, field_count, state, &rmc_report, rmc_utc_seconds, rmc_date_key,
		       rmc_milliseconds_of_day, rmc_epoch_valid)) {
		return false;
	}

	++state->decoded_rmc_sentences;
	const uint8_t rmc_quality_score = static_cast<uint8_t>((rmc_report.position_valid ? 4U : 0U)
					  + (rmc_report.position_data_valid ? 2U : 0U)
					  + (rmc_report.velocity_valid ? 1U : 0U));
	bool same_epoch{false};
	bool older_epoch{false};

	if (rmc_epoch_valid && state->last_rmc_epoch_valid) {
		older_epoch = rmc_date_key < state->last_rmc_date_key
			      || (rmc_date_key == state->last_rmc_date_key
				  && rmc_milliseconds_of_day < state->last_rmc_milliseconds_of_day);
		same_epoch = rmc_date_key == state->last_rmc_date_key
			     && rmc_milliseconds_of_day == state->last_rmc_milliseconds_of_day;
	}

	if (older_epoch || (same_epoch && rmc_quality_score <= state->last_rmc_quality_score)) {
		// 旧历元不能倒退缓存；同历元只允许数据有效性更完整的 RMC 替换旧报告。
		++state->rmc_duplicate_epochs;
		return false;
	}

	*report = rmc_report;

	if (rmc_epoch_valid) {
		state->last_rmc_date_key = rmc_date_key;
		state->last_rmc_milliseconds_of_day = rmc_milliseconds_of_day;
		state->last_rmc_epoch_valid = true;
		state->last_rmc_quality_score = rmc_quality_score;
	}

	state->report_output_delay_us = 0;
	state->report_velocity_latency_us = 0;
	state->report_reuses_bestnav_epoch = false;
	++state->rmc_reports_emitted;
	++state->reports_emitted;
	return true;
}

/**
 * @brief 功能：向 ASCII 行状态机送入一字节，完成时分发 NMEA 或 Unicore ASCII 消息。
 *
 * @param byte 输入参数：当前 UART 字节；'$' 或 '#' 开始的行会被缓存。
 * @param state 输入输出参数：ASCII 行缓存、各消息历元状态和诊断计数。
 * @param report 输出参数：有效且非重复的 RMC、GGA 或 BESTNAVA 完成时写入。
 * @return true 表示 report 已完整更新；false 表示需要继续收取或当前行无效。
 * @usage rtk_gps_parse() 对串口字节逐个调用。
 */
static bool consume_ascii_byte(uint8_t byte, RtkGpsParserState *state, rtk_gps_s *report)
{
	const char character = static_cast<char>(byte);

	if (character == '$' || character == '#') {
		state->line_length = 0;
		state->line[state->line_length++] = character;
		return false;
	}

	if (state->line_length == 0) {
		return false;
	}

	if (character == '\r' || character == '\n') {
		state->line[state->line_length] = '\0';
		bool report_ready{false};

		if (state->line[0] == '#') {
			++state->unicore_ascii_lines_seen;
			report_ready = parse_bestnava(state->line, state, report);

		} else {
			++state->nmea_lines_seen;
			report_ready = parse_sentence(state->line, state, report);
		}

		state->line_length = 0;
		return report_ready;
	}

	if (state->line_length >= RtkGpsParserState::LINE_BUFFER_SIZE - 1) {
		// 超长或损坏帧一直丢弃到下一个 '$'，避免覆盖解析器状态。
		state->line_length = 0;
		return false;
	}

	state->line[state->line_length++] = character;
	return false;
}

} // namespace

bool rtk_gps_parse(uint8_t byte, RtkGpsParserState *state, rtk_gps_s *report)
{
	if (state == nullptr || report == nullptr) {
		return false;
	}

	++state->bytes_seen;
	return consume_ascii_byte(byte, state, report);
}
