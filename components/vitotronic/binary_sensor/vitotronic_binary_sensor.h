#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/core/component.h"
#include "../codec.h"
#include "../vitotronic.h"

namespace esphome::vitotronic {

// On when the field is non-zero.
class VitotronicBinarySensor final : public Component, public binary_sensor::BinarySensor, public Datapoint {
 public:
  void dump_config() override;

  void set_field(FieldSpec field) { this->field_ = field; }

  void on_data(const uint8_t *data, uint8_t len) override;
  void on_unavailable() override { this->invalidate_state(); }

 protected:
  FieldSpec field_;
};

}  // namespace esphome::vitotronic
