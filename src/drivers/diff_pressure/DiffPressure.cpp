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

#include "DiffPressure.h"

DiffPressure::DiffPressure(const I2CSPIDriverConfig &config)
    : I2C(config), I2CSPIDriver(config),
      _cycle_perf(perf_alloc(PC_ELAPSED, MODULE_NAME ": cycle")),
      _comms_errors(
          perf_alloc(PC_COUNT, MODULE_NAME ": communication errors")) {}

DiffPressure::~DiffPressure() {
  ScheduleClear();
  perf_free(_cycle_perf);
  perf_free(_comms_errors);
}

int DiffPressure::init() {
  const int init_result = I2C::init();

  if (init_result != PX4_OK) {
    return init_result;
  }

  for (uint8_t sensor_index = 0; sensor_index < SENSOR_COUNT; ++sensor_index) {
    if (select_channel(sensor_index) != PX4_OK) {
      perf_count(_comms_errors);
      PX4_ERR("mux channel %u selection failed", sensor_index);
      continue;
    }

    // 0x40 selects the same 25 Hz continuous-output mode as the source driver.
    if (write_register(CTRL_REG1, CONTINUOUS_25_HZ) != PX4_OK) {
      perf_count(_comms_errors);
      PX4_ERR("sensor %u configuration failed", sensor_index);
    }
  }

  ScheduleOnInterval(SAMPLE_INTERVAL, SAMPLE_INTERVAL);
  return PX4_OK;
}

int DiffPressure::probe() {
  // The selected upstream commit deliberately removed startup validation and
  // fixes the array at eight sensors.
  return PX4_OK;
}

void DiffPressure::RunImpl() {
  if (should_exit()) {
    PX4_INFO("stopping");
    return;
  }

  perf_begin(_cycle_perf);
  measure_and_publish();
  perf_end(_cycle_perf);
}

void DiffPressure::measure_and_publish() {
  for (uint8_t sensor_index = 0; sensor_index < SENSOR_COUNT; ++sensor_index) {
    if (select_channel(sensor_index) != PX4_OK) {
      perf_count(_comms_errors);
      continue;
    }

    // Registers 0x28..0x2C contain 24-bit pressure followed by signed 16-bit
    // temperature.
    uint8_t raw_data[5]{};

    if (read_registers(PRESS_OUT_XL, raw_data, sizeof(raw_data)) != PX4_OK) {
      perf_count(_comms_errors);
      continue;
    }

    const uint32_t raw_pressure = (static_cast<uint32_t>(raw_data[2]) << 16) |
                                  (static_cast<uint32_t>(raw_data[1]) << 8) |
                                  static_cast<uint32_t>(raw_data[0]);
    const int16_t raw_temperature =
        static_cast<int16_t>((static_cast<uint16_t>(raw_data[4]) << 8) |
                             static_cast<uint16_t>(raw_data[3]));

    _diff_pressure.pressure[sensor_index] =
        static_cast<float>(raw_pressure) / 4096.0f;
    _diff_pressure.temperature[sensor_index] =
        static_cast<float>(raw_temperature) / 100.0f;
  }

  _diff_pressure.num = SENSOR_COUNT;
  _diff_pressure.timestamp = hrt_absolute_time();
  _diff_pressure_pub.publish(_diff_pressure);
}

int DiffPressure::select_channel(uint8_t channel) {
  if (channel >= SENSOR_COUNT) {
    return PX4_ERROR;
  }

  address_mux();
  const uint8_t channel_mask = static_cast<uint8_t>(1u << channel);
  return transfer(&channel_mask, sizeof(channel_mask), nullptr, 0);
}

int DiffPressure::read_registers(uint8_t reg, uint8_t *data, size_t length) {
  address_sensor();
  return transfer(&reg, sizeof(reg), data, length);
}

int DiffPressure::write_register(uint8_t reg, uint8_t value) {
  address_sensor();
  const uint8_t write_buffer[2]{reg, value};
  return transfer(write_buffer, sizeof(write_buffer), nullptr, 0);
}

void DiffPressure::print_status() {
  I2CSPIDriverBase::print_status();
  perf_print_counter(_cycle_perf);
  perf_print_counter(_comms_errors);
}

void DiffPressure::exit_and_cleanup() { I2CSPIDriverBase::exit_and_cleanup(); }
