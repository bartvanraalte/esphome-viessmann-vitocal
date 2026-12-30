#pragma once

// Listens to a Modbus RTU bus without ever sending: cuts the received bytes into frames (splitter.h), keeps the
// registers one server returns to the client's reads, and counts the rest. On the Vitocal it decodes what the
// controller reads from the outdoor unit (docs/outdoor-unit-modbus.md).
//
// Only registers somebody asked for are kept: those of the sensors, and the `registers:` list for lambdas. A value
// counts as current for `timeout` after the reply that carried it; get_register() is empty after that.

#include <string>
#include <vector>

#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/optional.h"
#include "splitter.h"

#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif

namespace esphome::modbus_sniffer {

enum class ValueType : uint8_t { U_WORD, S_WORD };

class ModbusSniffer : public PollingComponent, public uart::UARTDevice {
#ifdef USE_SENSOR
  SUB_SENSOR(frames)
  SUB_SENSOR(other_frames)
  SUB_SENSOR(unparsed_bytes)
#endif
#ifdef USE_TEXT_SENSOR
  SUB_TEXT_SENSOR(last_other_frame)
#endif

 public:
  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_address(uint8_t address) { this->address_ = address; }
  void set_timeout(uint32_t ms) { this->timeout_ms_ = ms; }
  // Every frame of our server to the log at DEBUG (they come at ~14/s); otherwise only at VERBOSE.
  void set_log_frames(bool log) { this->log_frames_ = log; }
  void add_register(uint16_t reg);
#ifdef USE_SENSOR
  void add_register_sensor(uint16_t reg, ValueType type, sensor::Sensor *sensor) {
    this->add_register(reg);
    this->register_sensors_.push_back({reg, type, sensor});
  }
#endif

  // The last value read of a kept register, empty if never read or older than the timeout.
  optional<uint16_t> get_register(uint16_t reg) const;

 protected:
  struct Kept {
    uint16_t reg;
    uint16_t value;
    uint32_t seen_ms;  // 0: never
  };
#ifdef USE_SENSOR
  struct RegisterSensor {
    uint16_t reg;
    ValueType type;
    sensor::Sensor *sensor;
  };
#endif

  Kept *find_(uint16_t reg);
  const Kept *find_(uint16_t reg) const;
  void on_frame_(const uint8_t *frame, size_t len, uint32_t now);
  void publish_counters_();

  uint8_t address_{0};
  uint32_t timeout_ms_{60000};
  bool log_frames_{false};
  std::vector<Kept> kept_;  // sorted by register, fixed after setup
#ifdef USE_SENSOR
  std::vector<RegisterSensor> register_sensors_;
#endif

  FrameSplitter splitter_;
  ReadTracker reads_;
  uint32_t frames_{0};
  uint32_t other_frames_{0};
  uint32_t unparsed_bytes_{0};
};

}  // namespace esphome::modbus_sniffer
