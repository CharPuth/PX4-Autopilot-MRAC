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
 * 它通过串口与传感器通信，定期读取数据并解析，然后将数据发布到PX4的uORB总线上。
 * 代码中使用了PX4的调度工作项机制来定期执行任务，并通过性能计数器来监控通信和采样性能。
 ****************************************************************************/

/**
 * @file UART.hpp
 * UART NMEA RMC/GGA and Unicore ASCII BESTNAVA differential GPS driver declaration.
 */

#pragma once

#include <termios.h>

#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/rtk_gps.h>

#include "uart_parser.h"

#define UART_DEFAULT_PORT "/dev/ttyS1"
#define UART_DATA_LEN     2048

using namespace time_literals;

// 在 PX4 飞控系统中，ScheduledWorkItem 是一个基类，用于实现 周期性任务调度。
// 它是 PX4 任务调度框架的一部分，允许开发者将任务（如传感器数据读取、控制算法等）注册到工作队列（work queue）中，并按指定的时间间隔执行。
class UART : public px4::ScheduledWorkItem
{

public:
	/**
	 * @brief 功能：创建绑定指定串口工作队列的差分 GPS 驱动对象。
	 * @param port 输入参数：NuttX 串口设备路径，例如 /dev/ttyS1。
	 * @return 输出：构造完成的 UART 对象。
	 * @usage uart start 命令解析 -d 参数后创建一次，随后调用 init()。
	 */
	UART(const char *port);

	/**
	 * @brief 功能：停止调度并释放性能计数器。
	 * @param 无。
	 * @return 无。
	 * @usage uart stop 或启动失败清理对象时调用。
	 */
	virtual ~UART();

	/**
	 * @brief 功能：验证并配置串口，然后启动周期读取。
	 * @param 无；串口路径来自构造函数。
	 * @return PX4_OK 表示初始化成功，负值表示打开或波特率配置失败。
	 * @usage UART 对象创建后由 uart::start() 调用一次。
	 */
	int init();

	/**
	 * @brief 功能：打印串口路径、RMC/GGA/BESTNAVA 解析统计和通信/采样性能计数器。
	 * @param 无。
	 * @return 无；信息写到 PX4 shell。
	 * @usage 执行 uart status 时调用。
	 */
	void print_info();

	/**
	 * @brief 功能：按需打印最近一帧差分 GPS 数值、fix 等级、有效性和协议缓存状态。
	 * @param 无。
	 * @return 无；诊断信息写到 PX4 shell。
	 * @usage 执行 uart print_my_info 时调用。
	 */
	void mx_print_info();

private:
	/**
	 * @brief 保存一个固定统计窗口内三种输入帧头的计数基线和最近频率。
	 * @usage update_frame_header_rates() 每秒更新一次，mx_print_info() 只读取已完成窗口。
	 */
	struct FrameHeaderRateState {
		hrt_abstime window_start{0}; ///< 当前统计窗口起点，单位 us。
		hrt_abstime last_window_duration{0}; ///< 最近一次已完成统计窗口的实际时长，单位 us。
		uint32_t rmc_count_at_start{0}; ///< 窗口起点累计 RMC 帧头数。
		uint32_t gga_count_at_start{0}; ///< 窗口起点累计 GGA 帧头数。
		uint32_t bestnava_count_at_start{0}; ///< 窗口起点累计 ASCII BESTNAVA 帧头数。
		float rmc_hz{0.f}; ///< 最近完整窗口内 RMC 帧头接收频率，单位 Hz。
		float gga_hz{0.f}; ///< 最近完整窗口内 GGA 帧头接收频率，单位 Hz。
		float bestnava_hz{0.f}; ///< 最近完整窗口内 ASCII BESTNAVA 帧头接收频率，单位 Hz。
		bool valid{false}; ///< 是否已经完成至少一个统计窗口。
	};

	/**
	 * @brief 功能：读取当前 UART 缓冲区、独立解析 RMC/GGA/BESTNAVA 并发布 rtk_gps。
	 * @param 无；使用对象持有的串口描述符与解析器状态。
	 * @return PX4_OK 表示本轮读取完成，0 表示无数据，-EAGAIN 表示应尽快补读，其他负值表示读取失败。
	 * @usage Run() 每个调度周期调用一次。
	 */
	int collect();

	/**
	 * @brief 功能：根据解析器累计帧头数更新最近一个固定窗口的接收频率。
	 * @param now 输入参数：当前 HRT 时间，单位 us。
	 * @return 无；结果缓存到 _frame_header_rates。
	 * @usage Run() 每个调度周期调用，包括串口暂时无数据时，以便断流频率归零。
	 */
	void update_frame_header_rates(hrt_abstime now);

	/**
	 * @brief 功能：打印 BESTNAVA 最近完整窗口的帧头接收频率。
	 * @param 无。
	 * @return 无；尚未完成第一个窗口时打印 warming up。
	 * @usage mx_print_info() 在其他数据状态之前调用，因此没有有效定位解时也能诊断输入频率。
	 */
	void print_frame_header_rates() const;

	/**
	 * @brief 功能：打开并配置 115200 8N1 raw 串口。
	 * @param 无；设备路径来自构造函数保存的 _port。
	 * @return PX4_OK 表示串口已可用，负值表示打开或 termios 配置失败。
	 * @usage init() 首次启动和 Run() 在 I/O 故障关闭描述符后的恢复路径调用。
	 */
	int open_serial_port();

	/**
	 * @brief 功能：给解析器原始报告填写各物理量的 HRT 采样时间。
	 * @param report 输入输出参数：解析器刚生成的 RMC、GGA 或 BESTNAVA 报告。
	 * @param reception_timestamp 输入参数：完整串口帧收齐时的 HRT 时间，单位 us。
	 * @return 无。
	 * @usage collect() 在缓存或发布任何原始报告之前调用。
	 */
	void timestamp_parser_report(rtk_gps_s &report, hrt_abstime reception_timestamp) const;

	/**
	 * @brief 功能：缓存原始 RMC/GGA/BESTNAVA，并按字段来源规则发布单一 rtk_gps。
	 * @param report 输入参数：已经填写时间戳和 source 的原始解析报告。
	 * @return 无；需要输出时直接发布到 _rtk_gps_pub。
	 * @usage collect() 每得到一条原始报告时调用；任一来源更新都重新按字段优先级发布。
	 */
	void cache_and_publish_report(const rtk_gps_s &report);

	/**
	 * @brief 功能：对新鲜 RMC/GGA/BESTNAVA 缓存的每个字段独立择优。
	 * @param now 输入参数：触发本次组合的 UART 接收时间，单位 us。
	 * @return 输出：每字段先选较高有效性等级；等级相同时按 RMC > GNGGA > BESTNAVA 选择。
	 * 已解码但等级为 INVALID 的原始值也保留在组合报告中供消费者诊断。
	 * @usage cache_and_publish_report() 在任一原始报告到达后调用。
	 */
	rtk_gps_s build_fused_report(hrt_abstime now) const;

	/**
	 * @brief 功能：判断一条协议缓存相对当前接收时刻是否仍可参与字段融合。
	 * @param report 输入参数：带 publication timestamp 的缓存报告。
	 * @param now 输入参数：当前原始报告的接收时间，单位 us。
	 * @return true 表示缓存未超时且时间没有倒退。
	 * @usage build_fused_report() 对三种缓存的各字段执行新鲜度检查时调用。
	 */
	static bool report_is_fresh(const rtk_gps_s &report, hrt_abstime now);

	/**
	 * @brief 功能：工作队列周期入口，确保串口打开并执行一次 collect()。
	 * @param 无。
	 * @return 无。
	 * @usage ScheduledWorkItem 按 start() 设置的周期自动调用。
	 */
	void Run() override;

	/**
	 * @brief 功能：启动差分 GPS UART 周期调度。
	 * @param 无。
	 * @return 无。
	 * @usage init() 完成串口验证后调用。
	 */
	void start();

	/**
	 * @brief 功能：取消差分 GPS UART 周期调度。
	 * @param 无。
	 * @return 无。
	 * @usage 析构函数调用，保证对象释放后不再进入 Run()。
	 */
	void stop();

	char _port[20] {}; // 用于存储串口设备的路径（例如 /dev/ttyS3）

	static constexpr int kCONVERSIONINTERVAL{9_ms};

	int _fd{-1}; // 这是一个文件描述符，用于表示打开的串口设备。初始值为 -1，表示串口设备尚未打开。
	static constexpr hrt_abstime REPORT_FUSION_MAX_AGE_US{250000}; ///< RMC/GGA/BESTNAVA 融合允许的最大接收时差，单位 us。
	static constexpr hrt_abstime FRAME_RATE_WINDOW_US{1000000}; ///< 帧头频率固定统计窗口，单位 us。

	hrt_abstime _last_read{0}; // 用于记录上一次从传感器成功读取数据的时间。
	//用于检测传感器数据的读取是否超时。如果当前时间与 _last_read 的时间差超过某个阈值，可能表示传感器通信出现问题。

	RtkGpsParserState _parser_state{}; ///< RMC/GGA 与 BESTNAVA 文本行的独立解析状态。
	FrameHeaderRateState _frame_header_rates{}; ///< print_my_info 使用的三类帧头频率缓存。
	rtk_gps_s _rtk_gps{}; ///< 最近一次真正发布的融合差分 GPS 状态；原始协议解析不得把它用作临时输出缓冲区。
	rtk_gps_s _rmc_report{}; ///< 最近一条 RMC 主状态；经纬度、水平速度和航迹优先取自这里。
	rtk_gps_s _gga_report{}; ///< 最近一条 GGA 状态；最终发布的 MSL 高度、fix 和卫星数优先取自这里。
	rtk_gps_s _bestnav_report{}; ///< 最近一条 BESTNAVA 状态；字段有效且更高优先级来源不可用时参与融合。
	uORB::Publication<rtk_gps_s> _rtk_gps_pub{ORB_ID(rtk_gps)}; ///< 发布差分 GPS 位置、速度、fix 和高度。

	perf_counter_t _comms_errors{perf_alloc(PC_COUNT, MODULE_NAME": com_err")};
	perf_counter_t _sample_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": read")};
};
