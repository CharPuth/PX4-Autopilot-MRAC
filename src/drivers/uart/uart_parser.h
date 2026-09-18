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

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <uORB/topics/rtk_gps.h>

/**
 * @brief RMC、GGA 与 Unicore ASCII BESTNAVA 字节流解析器的跨帧状态和诊断计数。
 *
 * @usage UART 驱动为每个实例持有一个状态对象；各协议分别完成校验、解码和历元去重。
 */
struct RtkGpsParserState {
	static constexpr size_t LINE_BUFFER_SIZE{512};
	char line[LINE_BUFFER_SIZE] {}; ///< 当前正在接收的 NMEA 或 Unicore ASCII 行，包含起始 '$' 或 '#'。
	size_t line_length{0}; ///< line 中已写入的字节数；0 表示尚未检测到帧头。
	uint32_t last_rmc_date_key{0}; ///< 最近已发布 RMC 的 UTC 日期键。
	uint32_t last_rmc_milliseconds_of_day{0}; ///< 最近已发布 RMC 的 UTC 日内毫秒。
	bool last_rmc_epoch_valid{false}; ///< 是否存在可用于拒绝重复 RMC 的已发布历元。
	uint8_t last_rmc_quality_score{0}; ///< 最近 RMC 历元的字段质量，用于允许同历元更完整的帧替换旧帧。
	uint32_t last_gga_milliseconds_of_day{0}; ///< 最近已发布 GGA 的 UTC 日内毫秒。
	bool last_gga_epoch_valid{false}; ///< 是否存在可用于拒绝重复 GGA 的已发布历元。
	uint8_t last_gga_quality_score{0}; ///< 最近 GGA 历元的字段质量，用于允许同历元更完整的帧替换旧帧。
	uint8_t last_bestnav_time_ref{0}; ///< 最近发布 BESTNAVA 的时间系统标识。
	uint16_t last_bestnav_week{0}; ///< 最近发布 BESTNAVA 的 GNSS 周数。
	uint32_t last_bestnav_ms{0}; ///< 最近发布 BESTNAVA 的周内毫秒。
	bool last_bestnav_epoch_valid{false}; ///< 是否已有 BESTNAVA 历元，用于重复历元复用首次接收时间。
	uint32_t report_output_delay_us{0}; ///< 当前 report 对应的接收机输出延迟，供 UART 回推 timestamp_sample。
	uint32_t report_velocity_latency_us{0}; ///< 当前 BESTNAVA 速度相对消息历元的额外延迟；NMEA 为 0。
	bool report_reuses_bestnav_epoch{false}; ///< 当前报告是否复用上一条 BESTNAVA 历元；UART 必须复用首次接收时间。
	uint64_t bytes_seen{0}; ///< 送入解析器的 UART 总字节数，用于判断串口是否实际收到数据。
	uint32_t nmea_lines_seen{0}; ///< 收到的以 '$' 开始并由 CR/LF 结束的 NMEA 行数。
	uint32_t nmea_checksum_failures{0}; ///< 带校验和但格式错误或异或校验失败的 NMEA 行数。
	uint32_t rmc_headers_seen{0}; ///< 完整 NMEA 行中识别到 `$--RMC,` 帧头的数量，不要求校验和正确。
	uint32_t rmc_sentences_seen{0}; ///< 通过校验和且句型为 RMC 的数量，含字段或定位状态无效的句子。
	uint32_t decoded_rmc_sentences{0}; ///< 校验和正确且字段结构完整、已解码的 RMC 数量，数据本身可以无效。
	uint32_t rmc_field_count_failures{0}; ///< 校验和正确但不足 10 个逗号字段的 RMC 数量。
	uint32_t rmc_utc_failures{0}; ///< 校验和正确但 UTC 时间字段无效的 RMC 数量。
	uint32_t rmc_date_failures{0}; ///< 校验和正确但日期不是合法 ddmmyy 的 RMC 数量。
	uint32_t rmc_position_failures{0}; ///< 校验和正确但状态、纬度或经度无效的 RMC 数量。
	uint32_t rmc_status_failures{0}; ///< position 失败中，状态字段不是精确 `A` 的 RMC 数量。
	uint32_t rmc_latitude_failures{0}; ///< position 失败中，纬度数值或 N/S 方向无效的 RMC 数量。
	uint32_t rmc_longitude_failures{0}; ///< position 失败中，经度数值或 E/W 方向无效的 RMC 数量。
	uint32_t rmc_speed_failures{0}; ///< 校验和正确但水平地速为空、非数字或为负的 RMC 数量。
	uint32_t rmc_duplicate_epochs{0}; ///< 字段有效但 UTC 历元重复或倒退而未输出的 RMC 数量。
	uint32_t gga_headers_seen{0}; ///< 完整 NMEA 行中识别到 `$--GGA,` 帧头的数量，不要求校验和正确。
	uint32_t gga_sentences_seen{0}; ///< 通过校验和且句型为 GGA 的数量，含字段或定位状态无效的句子。
	uint32_t decoded_gga_sentences{0}; ///< 校验和正确且字段结构完整、已解码的 GGA 数量，数据本身可以无效。
	uint32_t unicore_ascii_lines_seen{0}; ///< 收到的以 '#' 开始并由 CR/LF 结束的 Unicore ASCII 行数。
	uint32_t bestnava_headers_seen{0}; ///< 识别到 `#BESTNAVA,` 的数量，不要求 CRC 或字段正确。
	uint32_t bestnava_crc_failures{0}; ///< BESTNAVA 行中缺少合法 8 位 CRC 或 CRC32 不匹配的数量。
	uint32_t decoded_bestnava_sentences{0}; ///< CRC 正确且头/数据字段结构完整的 BESTNAVA 数量，数据本身可以无效。
	uint32_t rmc_reports_emitted{0}; ///< 通过校验和历元去重、返回给 UART 驱动的 RMC 报告数量。
	uint32_t gga_reports_emitted{0}; ///< 通过校验和历元去重、返回给 UART 驱动的 GGA 报告数量。
	uint32_t bestnav_reports_emitted{0}; ///< 通过 CRC 和结构检查、返回给 UART 驱动的 BESTNAVA 报告数量。
	uint32_t reports_emitted{0}; ///< 三种协议通过校验和历元去重后返回给 UART 驱动的报告总数。
};

/**
 * @brief 功能：逐字节且互相独立地解析 NMEA RMC/GGA 和 ASCII BESTNAVA。
 *
 * @param byte 输入参数：UART 当前收到的一个字节。
 * @param state 输入输出参数：ASCII 行、各消息历元去重状态和诊断计数。
 * @param report 输出参数：结构和校验合法的 RMC/GGA/BESTNAVA 到达时写入该类型独立报告。
	 * @return true 表示 report 已完整更新；false 表示帧未完成、结构/校验非法，或 NMEA 历元重复/倒退。
 *
 * @usage UART::collect() 对读取缓冲区中的每个字节调用一次；时间戳由调用者在发布前填写。
 */
bool rtk_gps_parse(uint8_t byte, RtkGpsParserState *state, rtk_gps_s *report);
