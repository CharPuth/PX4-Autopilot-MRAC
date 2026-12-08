/****************************************************************************
 *
 *   Copyright (C) 2020 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be used
 *    to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 ****************************************************************************/

#pragma once

#include <drivers/device/i2c.h>
#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/i2c_spi_buses.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/diff_pressure.h>

using namespace time_literals;

/**
 * Eight-channel pressure-array driver.
 *
 * A TCA9548A-compatible I2C switch exposes eight pressure sensors that share
 * address 0x5C. The driver selects one channel at a time and publishes a
 * complete pressure/temperature array on the diff_pressure uORB topic.
 */
class DiffPressure : public device::I2C, public I2CSPIDriver<DiffPressure> {
public:
  /**
   * 功能：创建八通道压力阵列驱动实例。
   * 输入输出参数：config 指定 I2C 总线、频率和初始复用器地址；无返回值。
   * 用法：由 I2CSPIDriver::module_start() 创建，不应由业务模块直接构造。
   */
  explicit DiffPressure(const I2CSPIDriverConfig &config);

  /**
   * 功能：停止调度并释放性能计数器。
   * 输入输出参数：无。
   * 用法：驱动 stop 或退出时由框架自动调用。
   */
  ~DiffPressure() override;

  /**
   * 功能：初始化 I2C、配置八个传感器并启动周期采样。
   * 输入输出参数：无输入；成功返回 PX4_OK，否则返回负错误码。
   * 用法：由驱动框架在 start 阶段调用。
   */
  int init() override;

  /**
   * 功能：打印 diffpressure 命令说明。
   * 输入输出参数：无。
   * 用法：执行无效命令或 diffpressure help 时由入口函数调用。
   */
  static void print_usage();

  /**
   * 功能：执行一次调度回调，采集并发布八通道数据。
   * 输入输出参数：无。
   * 用法：由 PX4 工作队列按 SAMPLE_INTERVAL 自动调用。
   */
  void RunImpl();

  /**
   * 功能：按目标实验版本的行为跳过传感器存在性校验。
   * 输入输出参数：无输入；始终返回 PX4_OK。
   * 用法：由 device::I2C::init() 调用；硬件故障通过运行期错误计数观察。
   */
  int probe() override;

protected:
  /**
   * 功能：打印驱动实例状态和性能/通信错误统计。
   * 输入输出参数：无。
   * 用法：执行 diffpressure status 时由框架调用。
   */
  void print_status() override;

  /**
   * 功能：执行驱动框架的退出清理。
   * 输入输出参数：无。
   * 用法：驱动收到 stop 请求后由工作队列调用。
   */
  void exit_and_cleanup() override;

private:
  static constexpr hrt_abstime SAMPLE_INTERVAL{5_ms};
  static constexpr uint8_t SENSOR_COUNT{8};
  static constexpr uint8_t MUX_ADDRESS{0x70};
  static constexpr uint8_t SENSOR_ADDRESS{0x5C};
  static constexpr uint8_t CTRL_REG1{0x10};
  static constexpr uint8_t PRESS_OUT_XL{0x28};
  static constexpr uint8_t CONTINUOUS_25_HZ{0x40};

  /**
   * 功能：轮询八个复用器通道并发布一组压力和温度。
   * 输入输出参数：无；结果写入 _diff_pressure 并发布。
   * 用法：仅由 RunImpl() 在工作队列上下文中调用。
   */
  void measure_and_publish();

  /**
   * 功能：选择 I2C 复用器的单个下游通道。
   * 输入输出参数：channel 为 0 到 7；成功返回 PX4_OK，否则返回错误码。
   * 用法：访问某个压力传感器之前调用。
   */
  int select_channel(uint8_t channel);

  /**
   * 功能：从当前复用器通道上的压力传感器连续读取寄存器。
   * 输入输出参数：reg 为起始寄存器，data 为输出缓冲区，length
   * 为字节数；返回传输状态。 用法：选择通道后读取压力和温度寄存器。
   */
  int read_registers(uint8_t reg, uint8_t *data, size_t length);

  /**
   * 功能：向当前复用器通道上的压力传感器写一个寄存器。
   * 输入输出参数：reg 为寄存器地址，value 为写入值；返回传输状态。
   * 用法：初始化时配置 CTRL_REG1。
   */
  int write_register(uint8_t reg, uint8_t value);

  /**
   * 功能：把底层 I2C 访问目标切换为复用器。
   * 输入输出参数：无。
   * 用法：只在 select_channel() 内调用。
   */
  void address_mux() { set_device_address(MUX_ADDRESS); }

  /**
   * 功能：把底层 I2C 访问目标切换为下游压力传感器。
   * 输入输出参数：无。
   * 用法：读写传感器寄存器前调用。
   */
  void address_sensor() { set_device_address(SENSOR_ADDRESS); }

  uORB::Publication<diff_pressure_s> _diff_pressure_pub{ORB_ID(diff_pressure)};
  diff_pressure_s _diff_pressure{};      ///< 最近一次完整发布的八通道数组。
  perf_counter_t _cycle_perf{nullptr};   ///< 单次八通道轮询的执行时间统计。
  perf_counter_t _comms_errors{nullptr}; ///< 复用器或传感器 I2C 传输失败次数。
};
