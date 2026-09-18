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

#include "UART.hpp"

#include <px4_platform_common/getopt.h>

/**
 * Local functions in support of the shell command.
 * namespace（命名空间）是 C++ 中的一个重要特性，用于组织代码、避免命名冲突，并提高代码的可读性和可维护性。
 * 它的主要作用是将代码中的标识符（如变量、函数、类等）分组，形成一个独立的作用域。
 */
namespace uart
{

UART *g_dev{nullptr}; // 指向UART对象的指针

int start(const char *port);
int status();
int print_my_info();
int stop();
int usage();

/**
 * @brief 功能：创建并初始化全局 UART 差分 GPS 驱动实例。
 * @param port 输入参数：要打开的 NuttX 串口设备路径。
 * @return PX4_OK 表示已启动或原本已运行，PX4_ERROR 表示创建/初始化失败。
 * @usage uart_main() 处理 `uart start -d <device>` 时调用。
 */
int start(const char *port)
{
	if (g_dev != nullptr) {
		PX4_ERR("already started");
		return PX4_OK;
	}

	// Instantiate the driver.
	g_dev = new UART(port);

	if (g_dev == nullptr) {
		PX4_ERR("driver start failed");
		return PX4_ERROR;
	}

	if (OK != g_dev->init()) {
		PX4_ERR("driver start failed");
		delete g_dev;
		g_dev = nullptr;
		return PX4_ERROR;
	}

	return PX4_OK;
}

/**
 * @brief 功能：输出 UART 驱动对象和性能计数器状态。
 * @param 无。
 * @return 0 表示已打印，1 表示驱动未运行。
 * @usage uart_main() 处理 `uart status` 时调用。
 */
int status()
{
	if (g_dev == nullptr) {
		PX4_ERR("driver not running");
		return 1;
	}

	printf("state @ %p\n", g_dev);
	g_dev->print_info();

	return 0;
}

/**
 * @brief 功能：输出最近发布的差分 GPS 位置、速度、fix 等级与有效性。
 * @param 无。
 * @return 0 表示已打印，1 表示驱动未运行。
 * @usage uart_main() 处理 `uart print_my_info` 时调用。
 */
int print_my_info()
{
	if (g_dev == nullptr) {
		PX4_ERR("driver not running");
		return 1;
	}

	g_dev->mx_print_info();
	return 0;
}

/**
 * @brief 功能：停止并释放全局 UART 差分 GPS 驱动实例。
 * @param 无。
 * @return PX4_OK 表示停止成功，1 表示驱动未运行。
 * @usage uart_main() 处理 `uart stop` 时调用。
 */
int stop()
{
	if (g_dev != nullptr) {
		delete g_dev;
		g_dev = nullptr;

	} else {
		PX4_ERR("driver not running");
		return 1;
	}

	return PX4_OK;
}

/**
 * @brief 功能：打印 UART 差分 GPS 模块命令和参数说明。
 * @param 无。
 * @return PX4_OK，表示使用说明已输出。
 * @usage 参数错误、未知命令或用户请求帮助时调用。
 */
int usage()
{
	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description

UART RMC/GNGGA/BESTNAVA driver that publishes differential GPS position, altitude, fix quality, and velocity.

Boards can start the driver on a configured serial port through SENS_UART_CFG.

### Examples

Attempt to start driver on a specified serial device.
$ uart start -d /dev/ttyS1
Stop driver
$ uart stop
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("rtk-gps uart", "driver");
	PRINT_MODULE_USAGE_SUBCATEGORY("rtk-gps");
	PRINT_MODULE_USAGE_COMMAND_DESCR("start","Start driver");
	PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, nullptr, "Serial device", false);
	PRINT_MODULE_USAGE_COMMAND_DESCR("status","Driver status");
	PRINT_MODULE_USAGE_COMMAND_DESCR("stop","Stop driver");
	PRINT_MODULE_USAGE_COMMAND_DESCR("test","Test driver (basic functional tests)");
	PRINT_MODULE_USAGE_COMMAND_DESCR("print_my_info","Print data");
	return PX4_OK;
}

} // namespace

/**
 * 这个函数 uart_main 是一个 命令行接口（CLI）的入口函数，用于处理用户通过命令行输入的参数和命令，并调用相应的功能函数（如启动、停止、查询状态等）。
 * extern "C" 用于告诉编译器：以 C 语言的方式处理函数名称，即禁止名称修饰。
 * 使用 __EXPORT 导出函数，使其对其他模块可见。
 * 启动设备： uart start -d /dev/ttyS1
 * 停止设备: uart stop
 * 查询状态：uart status
 * @param argc 输入参数：CLI 参数数量。
 * @param argv 输入参数：CLI 参数字符串数组。
 * @return 命令处理结果，PX4_OK 表示成功，PX4_ERROR/1 表示失败。
 * @usage 由 PX4 shell 以 `uart <command>` 形式调用。
 */
extern "C" __EXPORT int uart_main(int argc, char *argv[])
{
	int ch = 0;
	const char *device_path = UART_DEFAULT_PORT;
	int myoptind = 1;
	const char *myoptarg = nullptr;

	while ((ch = px4_getopt(argc, argv, "d:", &myoptind, &myoptarg)) != EOF) { // 用于解析命令行参数。接受串口设备路径
		switch (ch) {
		case 'd':
			device_path = myoptarg;
			break;

		default:
			PX4_WARN("Unknown option!");
			return PX4_ERROR;
		}
	}

	if (myoptind >= argc) {
		PX4_ERR("unrecognized command");
		return uart::usage();
	}

	if (!strcmp(argv[myoptind], "start")) {
		if (strcmp(device_path, "") != 0) {
			return uart::start(device_path);

		} else {
			PX4_WARN("Please specify device path!");
			return uart::usage();
		}

	} else if (!strcmp(argv[myoptind], "stop")) {
		return uart::stop();

	} else if (!strcmp(argv[myoptind], "status")) {
		return uart::status();
	} else if (!strcmp(argv[myoptind], "print_my_info")) {
		return uart::print_my_info();
	}

	return uart::usage();
}
