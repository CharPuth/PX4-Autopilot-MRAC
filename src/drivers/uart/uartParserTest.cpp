/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstring>

#include "uart_parser.h"

namespace
{

static constexpr uint32_t TEST_CRC32_REVERSED_POLYNOMIAL{0xEDB88320};
static constexpr double TEST_PI{3.14159265358979323846};
// 文档 7.3.26 的原始 ASCII 样例；CRC c1b4f7fe 独立验证 `#` 与 `*` 之间字节的 CRC32 范围。
static constexpr char BESTNAVA_DOCUMENT_SAMPLE[] =
	"#BESTNAVA,97,GPS,FINE,2294,472312000,0,0,18,16;SOL_COMPUTED,SINGLE,"
	"40.07895888272,116.23651029820,65.8312,-8.4925,WGS84,1.2221,1.1053,2.1970,\"0\","
	"0.000,0.000,50,28,28,0,1,12,12,41,SOL_COMPUTED,DOPPLER_VELOCITY,0.000,0.000,"
	"0.0046,335.592288,0.0045,0.0194,0.0123*c1b4f7fe\r\n";

/**
 * @brief 功能：独立计算测试帧使用的 Unicore CRC32。
 *
 * @param data 输入参数：待计算的帧头和载荷。
 * @param length 输入参数：不包含帧尾 CRC 的字节数。
 * @return 输出：初值为 0、无末尾取反的 32 位 CRC。
 * @usage 测试动态修改历元、解状态或 latency 后刷新帧尾，避免把 CRC 失败误判为字段逻辑失败。
 */
static uint32_t calculate_test_crc32(const uint8_t *data, size_t length)
{
	uint32_t crc{0};

	for (size_t byte_index = 0; byte_index < length; ++byte_index) {
		crc ^= data[byte_index];

		for (unsigned bit_index = 0; bit_index < 8; ++bit_index) {
			crc = (crc & 1U) ? ((crc >> 1) ^ TEST_CRC32_REVERSED_POLYNOMIAL) : (crc >> 1);
		}
	}

	return crc;
}

/**
 * @brief 功能：按当前 ASCII BESTNAVA 内容重新填写星号后的 8 位 CRC32。
 *
 * @param sentence 输入输出参数：由 BESTNAVA_DOCUMENT_SAMPLE 拷贝并修改字段后的完整行。
 * @return 无；找不到星号时不修改缓冲区。
 * @usage 构造 CRC 合法但解状态无效的 ASCII 帧，以验证解析与数据有效性已分层。
 */
static void refresh_bestnava_crc(std::array<char, sizeof(BESTNAVA_DOCUMENT_SAMPLE)> &sentence)
{
	char *asterisk = std::strrchr(sentence.data(), '*');

	if (asterisk == nullptr) {
		return;
	}

	const uint32_t crc = calculate_test_crc32(reinterpret_cast<const uint8_t *>(sentence.data() + 1),
			     static_cast<size_t>(asterisk - (sentence.data() + 1)));
	static constexpr char HEX_DIGITS[] {"0123456789abcdef"};

	for (unsigned index = 0; index < 8; ++index) {
		const unsigned shift = (7U - index) * 4U;
		asterisk[1 + index] = HEX_DIGITS[(crc >> shift) & 0xFU];
	}
}

/**
 * @brief 功能：把完整字节序列逐字节送入受测解析器。
 *
 * @param data 输入参数：待解析的字节序列。
 * @param length 输入参数：序列字节数。
 * @param state 输入输出参数：解析器跨帧状态。
 * @param report 输出参数：最后一条完整报告。
 * @return 输出：整个序列中产生可发布报告的次数。
 * @usage BESTNAVA 和 NMEA 测试统一使用，同时验证解析器可跨任意 UART read() 边界。
 */
static unsigned feed_bytes(const uint8_t *data, size_t length, RtkGpsParserState &state, rtk_gps_s &report)
{
	unsigned report_count{0};

	for (size_t index = 0; index < length; ++index) {
		if (rtk_gps_parse(data[index], &state, &report)) {
			++report_count;
		}
	}

	return report_count;
}

} // namespace

/**
 * @brief 功能：验证文档 7.3.26 的 ASCII BESTNAVA 样例按表 7-50/7-85 解码。
 *
 * @param 无；输入保持文档中的完整头、数据体和 CRC32。
 * @return 无；通过 GoogleTest 断言原始位置、速度、质量字段已解码，但解析器未填写有效性等级。
 * @usage 由 unit-uartParser 自动执行，防止 ASCII BESTNAVA 字段或 CRC 范围发生回归。
 */
TEST(UartParser, DecodesDocumentBestnavaAscii)
{
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(BESTNAVA_DOCUMENT_SAMPLE),
			     sizeof(BESTNAVA_DOCUMENT_SAMPLE) - 1, state, report), 1U);
	EXPECT_EQ(report.source, static_cast<uint8_t>(rtk_gps_s::SOURCE_BESTNAVA));
	EXPECT_NEAR(report.latitude_deg, 40.07895888272, 1e-10);
	EXPECT_NEAR(report.longitude_deg, 116.23651029820, 1e-10);
	EXPECT_NEAR(report.altitude_msl_m, 65.8312, 1e-6);
	EXPECT_NEAR(report.speed_m_s, 0.0046, 1e-7);
	const double expected_course_rad = (335.592288 - 360.0) * TEST_PI / 180.0;
	EXPECT_NEAR(report.course_rad, expected_course_rad, 1e-6);
	EXPECT_NEAR(report.velocity_ne_m_s[0], 0.0046 * std::cos(expected_course_rad), 1e-7);
	EXPECT_NEAR(report.velocity_ne_m_s[1], 0.0046 * std::sin(expected_course_rad), 1e-7);
	EXPECT_NEAR(report.velocity_down_m_s, -0.0045, 1e-7);
	EXPECT_EQ(report.fix_type, 3);
	EXPECT_EQ(report.position_solution_status, static_cast<uint8_t>(rtk_gps_s::SOLUTION_STATUS_COMPUTED));
	EXPECT_EQ(report.position_type, static_cast<uint8_t>(rtk_gps_s::SOLUTION_TYPE_SINGLE));
	EXPECT_EQ(report.velocity_solution_status, static_cast<uint8_t>(rtk_gps_s::SOLUTION_STATUS_COMPUTED));
	EXPECT_EQ(report.velocity_type, static_cast<uint8_t>(rtk_gps_s::SOLUTION_TYPE_DOPPLER_VELOCITY));
	EXPECT_EQ(report.satellites_tracked, 50);
	EXPECT_EQ(report.satellites_used, 28);
	EXPECT_NEAR(report.latitude_std_m, 1.2221, 1e-6);
	EXPECT_NEAR(report.longitude_std_m, 1.1053, 1e-6);
	EXPECT_NEAR(report.altitude_std_m, 2.1970, 1e-6);
	EXPECT_NEAR(report.position_differential_age_s, 0.0, 1e-7);
	EXPECT_NEAR(report.position_solution_age_s, 0.0, 1e-7);
	EXPECT_NEAR(report.velocity_latency_s, 0.0, 1e-7);
	EXPECT_NEAR(report.velocity_differential_age_s, 0.0, 1e-7);
	EXPECT_NEAR(report.horizontal_speed_std_m_s, 0.0123, 1e-7);
	EXPECT_NEAR(report.vertical_speed_std_m_s, 0.0194, 1e-7);
	EXPECT_EQ(report.extended_solution_status, 0x12);
	EXPECT_FALSE(report.rtk_solution_checked);
	EXPECT_EQ(report.latitude_validity, static_cast<uint8_t>(rtk_gps_s::DATA_VALIDITY_INVALID));
	EXPECT_EQ(report.longitude_validity, static_cast<uint8_t>(rtk_gps_s::DATA_VALIDITY_INVALID));
	EXPECT_EQ(report.altitude_validity, static_cast<uint8_t>(rtk_gps_s::DATA_VALIDITY_INVALID));
	EXPECT_EQ(report.speed_validity, static_cast<uint8_t>(rtk_gps_s::DATA_VALIDITY_INVALID));
	EXPECT_EQ(report.velocity_n_validity, static_cast<uint8_t>(rtk_gps_s::DATA_VALIDITY_INVALID));
	EXPECT_EQ(report.velocity_e_validity, static_cast<uint8_t>(rtk_gps_s::DATA_VALIDITY_INVALID));
	EXPECT_EQ(report.velocity_down_validity, static_cast<uint8_t>(rtk_gps_s::DATA_VALIDITY_INVALID));
	EXPECT_EQ(report.course_validity, static_cast<uint8_t>(rtk_gps_s::DATA_VALIDITY_INVALID));
	EXPECT_FALSE(report.position_valid);
	EXPECT_FALSE(report.altitude_valid);
	EXPECT_FALSE(report.velocity_valid);
	EXPECT_FALSE(report.velocity_ne_valid);
	EXPECT_FALSE(report.velocity_down_valid);
	EXPECT_EQ(state.unicore_ascii_lines_seen, 1U);
	EXPECT_EQ(state.bestnava_headers_seen, 1U);
	EXPECT_EQ(state.decoded_bestnava_sentences, 1U);
	EXPECT_EQ(state.bestnava_crc_failures, 0U);
	EXPECT_EQ(state.bestnav_reports_emitted, 1U);
	EXPECT_EQ(state.reports_emitted, 1U);
}

/**
 * @brief 功能：验证 BESTNAVA 的 8 位 ASCII CRC 错误时不得生成报告。
 *
 * @param 无；复制文档样例并破坏 CRC 最后一位。
 * @return 无；通过 GoogleTest 断言帧头有计数、CRC 失败有计数且报告数为零。
 * @usage 由 unit-uartParser 自动执行，防止损坏的 ASCII BESTNAVA 刷新控制状态。
 */
TEST(UartParser, RejectsBestnavaAsciiBadCrc)
{
	std::array<char, sizeof(BESTNAVA_DOCUMENT_SAMPLE)> sentence{};
	std::memcpy(sentence.data(), BESTNAVA_DOCUMENT_SAMPLE, sentence.size());
	sentence[sentence.size() - 4] =
		'0'; // 原字符串最后三字节是 'e'、CR、LF、NUL，此处只破坏 CRC 数字。
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(sentence.data()), sentence.size() - 1, state, report), 0U);
	EXPECT_EQ(state.unicore_ascii_lines_seen, 1U);
	EXPECT_EQ(state.bestnava_headers_seen, 1U);
	EXPECT_EQ(state.bestnava_crc_failures, 1U);
	EXPECT_EQ(state.decoded_bestnava_sentences, 0U);
	EXPECT_EQ(state.bestnav_reports_emitted, 0U);
}

/**
 * @brief 功能：验证 CRC 正确但解状态和历元无效的 BESTNAVA 仍会生成报告。
 *
 * @param 无；把文档样例的位置 SOL_COMPUTED 和 GNSS 周改成无效文本并刷新 CRC。
 * @return 无；通过 GoogleTest 断言原始数值保留，解析器仍不填写任何 validity。
 * @usage 由 unit-uartParser 自动执行，覆盖 ASCII BESTNAVA 的“合法帧先接收”契约。
 */
TEST(UartParser, ReportsBestnavaWithInvalidData)
{
	std::array<char, sizeof(BESTNAVA_DOCUMENT_SAMPLE)> sentence{};
	std::memcpy(sentence.data(), BESTNAVA_DOCUMENT_SAMPLE, sentence.size());
	char *data_fields = std::strchr(sentence.data(), ';');
	char *week_field = std::strstr(sentence.data(), ",2294,");
	ASSERT_NE(data_fields, nullptr);
	ASSERT_NE(week_field, nullptr);
	data_fields[1] = 'X'; // 仅改变位置解状态，保持字段数和字段长度不变。
	week_field[1] = 'X'; // 把 GNSS 周变成非数字字段，验证历元无效不会丢弃整帧。
	refresh_bestnava_crc(sentence);
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(sentence.data()), sentence.size() - 1, state, report), 1U);
	EXPECT_EQ(state.decoded_bestnava_sentences, 1U);
	EXPECT_EQ(state.bestnav_reports_emitted, 1U);
	EXPECT_EQ(report.position_solution_status, static_cast<uint8_t>(rtk_gps_s::SOLUTION_STATUS_UNKNOWN));
	EXPECT_FALSE(report.position_data_valid);
	EXPECT_FALSE(report.position_valid);
	EXPECT_FALSE(report.altitude_valid);
	EXPECT_NEAR(report.latitude_deg, 40.07895888272, 1e-10);
	EXPECT_NEAR(report.altitude_msl_m, 65.8312, 1e-6);
	EXPECT_NEAR(report.speed_m_s, 0.0046, 1e-7);
	EXPECT_FALSE(report.velocity_valid);
}

/**
 * @brief 功能：验证同一历元的两条 CRC 合法 BESTNAVA 都会输出，不由解析器按质量或历元去重。
 *
 * @param 无；连续两次输入完全相同的文档样例。
 * @return 无；通过 GoogleTest 断言两帧均解码并返回，第二帧只标记为复用物理历元。
 * @usage 由 unit-uartParser 自动执行，锁定“帧合法即解析，可靠性由发布层判断”的契约。
 */
TEST(UartParser, EmitsEveryCrcValidBestnavaFrame)
{
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(BESTNAVA_DOCUMENT_SAMPLE),
			     sizeof(BESTNAVA_DOCUMENT_SAMPLE) - 1, state, report), 1U);
	EXPECT_FALSE(state.report_reuses_bestnav_epoch);
	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(BESTNAVA_DOCUMENT_SAMPLE),
			     sizeof(BESTNAVA_DOCUMENT_SAMPLE) - 1, state, report), 1U);
	EXPECT_TRUE(state.report_reuses_bestnav_epoch);
	EXPECT_EQ(state.bestnava_headers_seen, 2U);
	EXPECT_EQ(state.decoded_bestnava_sentences, 2U);
	EXPECT_EQ(state.bestnav_reports_emitted, 2U);
	EXPECT_EQ(state.reports_emitted, 2U);
}

/**
 * @brief 功能：验证附件中的 RMC/GNGGA 样例与 ASCII BESTNAVA 可以交错且独立输出。
 *
 * @param 无；依次送入文档 RMC、GNGGA、BESTNAVA 和下一帧 20 Hz RMC。
 * @return 无；通过 GoogleTest 断言四帧各自产生报告，且一种协议不阻塞另一种协议。
 * @usage 由 unit-uartParser 自动执行，覆盖 RMC/GNGGA 20 Hz 与 BESTNAVA 10 Hz 交错输入。
 */
TEST(UartParser, ParsesRmcGgaAndBestnavaIndependently)
{
	static constexpr char FIRST_RMC[] =
		"$GNRMC,054733.00,A,4004.73893635,N,11614.19823325,E,0.002,155.1,301221,6.9,W,A,V*4B\r\n";
	static constexpr char GGA[] =
		"$GNGGA,054733.00,4004.73893635,N,11614.19823325,E,4,28,0.7,61.1234,M,-8.4923,M,0.5,0001*7C\r\n";
	static constexpr char SECOND_RMC[] =
		"$GNRMC,054733.05,A,4004.73893635,N,11614.19823325,E,0.002,155.1,301221,6.9,W,A,V*4E\r\n";
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(FIRST_RMC), sizeof(FIRST_RMC) - 1, state, report), 1U);
	EXPECT_EQ(report.source, static_cast<uint8_t>(rtk_gps_s::SOURCE_RMC));
	EXPECT_NEAR(report.latitude_deg, 40.0789822725, 1e-10);
	EXPECT_NEAR(report.longitude_deg, 116.236637220833, 1e-10);
	EXPECT_NEAR(report.speed_m_s, 0.002f * 0.514444444f, 1e-7f);
	EXPECT_FALSE(report.altitude_valid);
	EXPECT_FALSE(report.velocity_down_valid);

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(GGA), sizeof(GGA) - 1, state, report), 1U);
	EXPECT_EQ(report.source, static_cast<uint8_t>(rtk_gps_s::SOURCE_GGA));
	EXPECT_NEAR(report.altitude_msl_m, 61.1234, 1e-6);
	EXPECT_TRUE(report.altitude_valid);
	EXPECT_FALSE(report.velocity_valid);

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(BESTNAVA_DOCUMENT_SAMPLE),
			     sizeof(BESTNAVA_DOCUMENT_SAMPLE) - 1, state, report), 1U);
	EXPECT_EQ(report.source, static_cast<uint8_t>(rtk_gps_s::SOURCE_BESTNAVA));
	EXPECT_NEAR(report.altitude_msl_m, 65.8312, 1e-6);
	EXPECT_FALSE(report.altitude_valid);
	EXPECT_EQ(report.altitude_validity, static_cast<uint8_t>(rtk_gps_s::DATA_VALIDITY_INVALID));

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(SECOND_RMC), sizeof(SECOND_RMC) - 1, state, report), 1U);
	EXPECT_EQ(report.source, static_cast<uint8_t>(rtk_gps_s::SOURCE_RMC));
	EXPECT_FALSE(report.altitude_valid);
	EXPECT_EQ(state.nmea_lines_seen, 3U);
	EXPECT_EQ(state.rmc_headers_seen, 2U);
	EXPECT_EQ(state.rmc_sentences_seen, 2U);
	EXPECT_EQ(state.decoded_rmc_sentences, 2U);
	EXPECT_EQ(state.gga_headers_seen, 1U);
	EXPECT_EQ(state.gga_sentences_seen, 1U);
	EXPECT_EQ(state.decoded_gga_sentences, 1U);
	EXPECT_EQ(state.bestnava_headers_seen, 1U);
	EXPECT_EQ(state.decoded_bestnava_sentences, 1U);
	EXPECT_EQ(state.rmc_reports_emitted, 2U);
	EXPECT_EQ(state.gga_reports_emitted, 1U);
	EXPECT_EQ(state.bestnav_reports_emitted, 1U);
	EXPECT_EQ(state.reports_emitted, 4U);
}

/**
 * @brief 功能：验证 GNGGA 的 MSL 高度、RTK fix、卫星数及独立 20 Hz 历元去重。
 *
 * @param 无；连续送入同一 UTC 的重复 GNGGA，再送入下一条 50 ms 历元。
 * @return 无；通过 GoogleTest 断言高度来源字段和 GGA 专用诊断计数。
 * @usage 由 unit-uartParser 自动执行，防止 GGA 被误当作未知 NMEA 或重复 RMC。
 */
TEST(UartParser, DecodesGnggaAltitudeAndIndependentEpoch)
{
	static constexpr char FIRST_GGA[] =
		"$GNGGA,054733.00,4004.73893635,N,11614.19823325,E,4,28,0.7,61.1234,M,-8.4923,M,0.5,0001*7C\r\n";
	static constexpr char SECOND_GGA[] =
		"$GNGGA,054733.05,4004.73893635,N,11614.19823325,E,4,28,0.7,61.2234,M,-8.4923,M,0.5,0001*7A\r\n";
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(FIRST_GGA), sizeof(FIRST_GGA) - 1, state, report), 1U);
	EXPECT_EQ(report.source, static_cast<uint8_t>(rtk_gps_s::SOURCE_GGA));
	EXPECT_NEAR(report.latitude_deg, 40.0789822725, 1e-10);
	EXPECT_NEAR(report.longitude_deg, 116.236637220833, 1e-10);
	EXPECT_NEAR(report.altitude_msl_m, 61.1234, 1e-6);
	EXPECT_EQ(report.fix_type, 6);
	EXPECT_EQ(report.satellites_used, 28);
	EXPECT_TRUE(report.position_valid);
	EXPECT_TRUE(report.altitude_valid);
	EXPECT_FALSE(report.velocity_valid);
	EXPECT_FALSE(report.velocity_ne_valid);
	EXPECT_FALSE(report.velocity_down_valid);

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(FIRST_GGA), sizeof(FIRST_GGA) - 1, state, report), 0U);
	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(SECOND_GGA), sizeof(SECOND_GGA) - 1, state, report), 1U);
	EXPECT_NEAR(report.altitude_msl_m, 61.2234, 1e-6);
	EXPECT_EQ(state.gga_sentences_seen, 3U);
	EXPECT_EQ(state.gga_headers_seen, 3U);
	EXPECT_EQ(state.decoded_gga_sentences, 3U);
	EXPECT_EQ(state.gga_reports_emitted, 2U);
	EXPECT_EQ(state.rmc_reports_emitted, 0U);
	EXPECT_EQ(state.bestnav_reports_emitted, 0U);
	EXPECT_EQ(state.reports_emitted, 2U);
}

/**
 * @brief 功能：验证校验和正确但无定位解的 GNGGA 仍会生成带无效标志的报告。
 *
 * @param 无；送入 quality=0、卫星数为 0 且高度为空的校验和正确 GNGGA。
 * @return 无；通过 GoogleTest 断言整帧被解码，原始坐标保留，fix/高度 validity 为 false。
 * @usage 由 unit-uartParser 自动执行，覆盖“帧合法性”与“数据有效性”分层。
 */
TEST(UartParser, ReportsGnggaWithoutFixOrAltitude)
{
	static constexpr char NO_FIX_GGA[] =
		"$GNGGA,054733.10,4004.73893635,N,11614.19823325,E,0,00,99.9,,M,,M,,*7D\r\n";
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(NO_FIX_GGA), sizeof(NO_FIX_GGA) - 1, state, report), 1U);
	EXPECT_EQ(report.source, static_cast<uint8_t>(rtk_gps_s::SOURCE_GGA));
	EXPECT_TRUE(report.position_data_valid);
	EXPECT_FALSE(report.position_valid);
	EXPECT_FALSE(report.altitude_valid);
	EXPECT_NEAR(report.latitude_deg, 40.0789822725, 1e-10);
	EXPECT_NEAR(report.longitude_deg, 116.236637220833, 1e-10);
	EXPECT_TRUE(std::isnan(report.altitude_msl_m));
	EXPECT_EQ(state.gga_sentences_seen, 1U);
	EXPECT_EQ(state.gga_headers_seen, 1U);
	EXPECT_EQ(state.decoded_gga_sentences, 1U);
	EXPECT_EQ(state.gga_reports_emitted, 1U);
	EXPECT_EQ(state.reports_emitted, 1U);
}

/**
 * @brief 功能：验证 RMC 可以独立发布，乱序 RMC 也不会覆盖较新状态。
 *
 * @param 无；先发送 12:00:02 RMC，再发送 12:00:01 RMC，期间没有其他协议输入。
 * @return 无；通过 GoogleTest 断言第一条立即输出，第二条被拒绝且结果保持为较新 RMC。
 * @usage 由 unit-uartParser 自动执行，覆盖接收机只配置 RMC+BESTNAVA 的实际场景。
 */
TEST(UartParser, PublishesStandaloneRmcAndRejectsOlderEpoch)
{
	static constexpr char NEWER_RMC[] =
		"$GNRMC,120002.00,A,4004.73750,N,11614.19062,E,2.0,90.0,090926,,,A*77\r\n";
	static constexpr char OLDER_RMC[] =
		"$GNRMC,120001.00,A,4104.73750,N,11714.19062,E,9.0,180.0,090926,,,A*4F\r\n";
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(NEWER_RMC), sizeof(NEWER_RMC) - 1, state, report), 1U);
	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(OLDER_RMC), sizeof(OLDER_RMC) - 1, state, report), 0U);
	EXPECT_NEAR(report.latitude_deg, 40.078958333333, 1e-9);
	EXPECT_NEAR(report.longitude_deg, 116.236510333333, 1e-9);
	EXPECT_NEAR(report.speed_m_s, 2.f * 0.514444444f, 1e-6f);
	EXPECT_FALSE(report.altitude_valid);
	EXPECT_TRUE(std::isnan(report.altitude_msl_m));
	EXPECT_EQ(state.rmc_sentences_seen, 2U);
	EXPECT_EQ(state.rmc_headers_seen, 2U);
	EXPECT_EQ(state.decoded_rmc_sentences, 2U);
	EXPECT_EQ(state.rmc_reports_emitted, 1U);
	EXPECT_EQ(state.reports_emitted, 1U);
}

/**
 * @brief 功能：验证 RMC 原始空格参与校验和，但校验后不会破坏状态、方向和坐标解析。
 *
 * @param 无；输入在 A、N、E 三个单字符字段前带空格，并使用包含这些空格的正确 NMEA 校验和。
 * @return 无；通过 GoogleTest 断言 RMC 正常输出且没有 position 拒绝。
 * @usage 由 unit-uartParser 自动执行，覆盖接收机实际输出与旧 remove_spaces() 行为。
 */
TEST(UartParser, ParsesRmcSpacesAfterRawChecksumValidation)
{
	static constexpr char RMC_WITH_SPACES[] =
		"$GNRMC,054733.00, A,4004.73893635, N,11614.19823325, E,0.002,155.1,301221,6.9,W,A,V*6B\r\n";
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(RMC_WITH_SPACES),
			     sizeof(RMC_WITH_SPACES) - 1, state, report), 1U);
	EXPECT_EQ(report.source, static_cast<uint8_t>(rtk_gps_s::SOURCE_RMC));
	EXPECT_NEAR(report.latitude_deg, 40.0789822725, 1e-10);
	EXPECT_NEAR(report.longitude_deg, 116.236637220833, 1e-10);
	EXPECT_EQ(state.nmea_checksum_failures, 0U);
	EXPECT_EQ(state.decoded_rmc_sentences, 1U);
	EXPECT_EQ(state.rmc_position_failures, 0U);
	EXPECT_EQ(state.rmc_reports_emitted, 1U);
}

/**
 * @brief 功能：验证校验和正确但数据无效的 RMC 仍被接收，并按原因记录有效性诊断。
 *
 * @param 无；分别送入状态 V、空地速和空日期三条校验和正确的 RMC。
 * @return 无；通过 GoogleTest 断言 position、speed、date 三个拒绝计数互相独立。
 * @usage 由 unit-uartParser 自动执行，并与 uart status/print_my_info 的 RMC rejects 输出对应。
 */
TEST(UartParser, ReportsRmcFieldRejectionReasons)
{
	static constexpr char INVALID_POSITION_RMC[] =
		"$GNRMC,120002.00,V,4004.73750,N,11614.19062,E,2.0,90.0,090926,,,A*60\r\n";
	static constexpr char INVALID_SPEED_RMC[] =
		"$GNRMC,120003.00,A,4004.73750,N,11614.19062,E,,90.0,090926,,,A*5A\r\n";
	static constexpr char INVALID_DATE_RMC[] =
		"$GNRMC,120004.00,A,4004.73750,N,11614.19062,E,2.0,90.0,,,,A*75\r\n";
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(INVALID_POSITION_RMC),
			     sizeof(INVALID_POSITION_RMC) - 1, state, report), 1U);
	EXPECT_TRUE(report.position_data_valid);
	EXPECT_FALSE(report.position_valid);
	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(INVALID_SPEED_RMC),
			     sizeof(INVALID_SPEED_RMC) - 1, state, report), 1U);
	EXPECT_FALSE(report.velocity_valid);
	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(INVALID_DATE_RMC),
			     sizeof(INVALID_DATE_RMC) - 1, state, report), 1U);
	EXPECT_EQ(state.rmc_headers_seen, 3U);
	EXPECT_EQ(state.rmc_sentences_seen, 3U);
	EXPECT_EQ(state.decoded_rmc_sentences, 3U);
	EXPECT_EQ(state.rmc_position_failures, 1U);
	EXPECT_EQ(state.rmc_status_failures, 1U);
	EXPECT_EQ(state.rmc_latitude_failures, 0U);
	EXPECT_EQ(state.rmc_longitude_failures, 0U);
	EXPECT_EQ(state.rmc_speed_failures, 1U);
	EXPECT_EQ(state.rmc_date_failures, 1U);
	EXPECT_EQ(state.rmc_utc_failures, 0U);
	EXPECT_EQ(state.rmc_reports_emitted, 3U);
	EXPECT_EQ(state.reports_emitted, 3U);
}

/**
 * @brief 功能：验证靠近行缓冲区末尾的截断 NMEA 校验和被安全拒绝。
 *
 * @param 无；构造最后一个已存字符为星号、但没有两个校验字符的最长可结束 NMEA 行。
 * @return 无；通过 GoogleTest 断言无报告，ASan 同时检查解析器没有越界读取。
 * @usage 由 unit-uartParser 自动执行，覆盖损坏串口行的边界条件。
 */
TEST(UartParser, RejectsTruncatedChecksumAtLineBufferBoundary)
{
	std::array < uint8_t, RtkGpsParserState::LINE_BUFFER_SIZE - 1 > truncated_sentence{};
	truncated_sentence[0] = '$';

	for (size_t index = 1; index + 1 < truncated_sentence.size(); ++index) {
		truncated_sentence[index] = 'X';
	}

	truncated_sentence.back() = '*';
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(truncated_sentence.data(), truncated_sentence.size(), state, report), 0U);
	static constexpr uint8_t NEWLINE{'\n'};
	EXPECT_EQ(feed_bytes(&NEWLINE, 1, state, report), 0U);
	EXPECT_EQ(state.nmea_lines_seen, 1U);
	EXPECT_EQ(state.nmea_checksum_failures, 1U);
}

/**
 * @brief 功能：验证可识别的 RMC/GNGGA 帧头在校验和失败时仍计入接收频率源计数。
 *
 * @param 无；分别送入一条带故意错误校验和的 RMC 和 GNGGA。
 * @return 无；通过 GoogleTest 断言 header 计数增加，但 checksum_ok/report 计数不增加。
 * @usage 由 unit-uartParser 自动执行，保证 print_my_info 能区分“未收到”和“收到但校验失败”。
 */
TEST(UartParser, CountsRecognizedHeadersBeforeChecksumValidation)
{
	static constexpr char BAD_RMC[] = "$GNRMC,1*00\r\n";
	static constexpr char BAD_GGA[] = "$GNGGA,1*00\r\n";
	RtkGpsParserState state{};
	rtk_gps_s report{};

	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(BAD_RMC), sizeof(BAD_RMC) - 1, state, report), 0U);
	EXPECT_EQ(feed_bytes(reinterpret_cast<const uint8_t *>(BAD_GGA), sizeof(BAD_GGA) - 1, state, report), 0U);
	EXPECT_EQ(state.rmc_headers_seen, 1U);
	EXPECT_EQ(state.gga_headers_seen, 1U);
	EXPECT_EQ(state.nmea_checksum_failures, 2U);
	EXPECT_EQ(state.rmc_sentences_seen, 0U);
	EXPECT_EQ(state.gga_sentences_seen, 0U);
	EXPECT_EQ(state.reports_emitted, 0U);
}
