/****************************************************************************
 *
 *   Copyright (C) 2020-2021 PX4 Development Team. All rights reserved.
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

/**
 * @file diffpressure_main.cpp
 *
 * Command entry point for the eight-channel I2C pressure-array driver.
 */

#include "DiffPressure.h"

#include <px4_platform_common/module.h>

void DiffPressure::print_usage() {
  PRINT_MODULE_DESCRIPTION(
      R"DESCR_STR(
### Description

Polls eight pressure sensors at address 0x5C through an I2C multiplexer at
address 0x70 and publishes the pressure/temperature arrays as diff_pressure.
)DESCR_STR");
  PRINT_MODULE_USAGE_NAME("diffpressure", "driver");
  PRINT_MODULE_USAGE_COMMAND("start");
  PRINT_MODULE_USAGE_PARAMS_I2C_SPI_DRIVER(true, false);
  PRINT_MODULE_USAGE_PARAMS_I2C_ADDRESS(0x70);
  PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
}

/**
 * 功能：解析 diffpressure 的 start、stop、status 命令并调用通用 I2C 驱动框架。
 * 输入输出参数：argc/argv 为 PX4 Shell 参数；返回 0 表示成功，负值表示失败。
 * 用法：在 PX4 Shell 执行 diffpressure start、stop 或 status。
 */
extern "C" int diffpressure_main(int argc, char *argv[]) {
  using ThisDriver = DiffPressure;
  BusCLIArguments cli{true, false};
  cli.default_i2c_frequency = 400000;
  cli.i2c_address = 0x70;

  const char *verb = cli.parseDefaultArguments(argc, argv);

  if (!verb) {
    ThisDriver::print_usage();
    return PX4_ERROR;
  }

  // 0x13 is retained from the source driver as its private iterator device
  // type.
  BusInstanceIterator iterator(MODULE_NAME, cli, 0x13);

  if (!strcmp(verb, "start")) {
    return ThisDriver::module_start(cli, iterator);
  }

  if (!strcmp(verb, "stop")) {
    return ThisDriver::module_stop(iterator);
  }

  if (!strcmp(verb, "status")) {
    return ThisDriver::module_status(iterator);
  }

  ThisDriver::print_usage();
  return PX4_ERROR;
}
