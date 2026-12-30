#pragma once

#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"
#include "../codec.h"
#include "../vitotronic.h"

namespace esphome::vitotronic {

class VitotronicSensor final : public Component, public sensor::Sensor, public Datapoint {
 public:
  void dump_config() override;

  void set_field(FieldSpec field) { this->field_ = field; }
  void set_scale(float scale) { this->scale_ = scale; }
  void set_add(float add) { this->add_ = add; }
  // Sensor-status field next to the value (0 = sensor OK); anything else publishes NaN.
  void set_status_field(FieldSpec field) {
    this->status_ = field;
    this->has_status_ = true;
  }

  void on_data(const uint8_t *data, uint8_t len) override;
  void on_unavailable() override;

 protected:
  FieldSpec field_;
  FieldSpec status_;
  bool has_status_{false};
  float scale_{1.0f};
  float add_{0.0f};
};

}  // namespace esphome::vitotronic
