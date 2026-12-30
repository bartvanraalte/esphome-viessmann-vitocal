#pragma once

#include "esphome/components/number/number.h"
#include "esphome/core/component.h"
#include "../codec.h"
#include "../vitotronic.h"

namespace esphome::vitotronic {

// A setting with a numeric value. min/max come from the YAML and are enforced here, before
// the hub's own guards; HA's slider limits are only a convenience.
class VitotronicNumber final : public Component, public number::Number, public Datapoint {
 public:
  void dump_config() override;

  void set_hub(Vitotronic *hub) { this->hub_ = hub; }
  void set_field(FieldSpec field) { this->field_ = field; }
  void set_scale(float scale) { this->scale_ = scale; }
  void set_add(float add) { this->add_ = add; }
  void set_limits(float min, float max) {
    this->min_ = min;
    this->max_ = max;
  }

  void on_data(const uint8_t *data, uint8_t len) override;
  void on_unavailable() override;
  void on_write_done(bool ok) override;

 protected:
  void control(float value) override;

  Vitotronic *hub_{nullptr};
  FieldSpec field_;
  float scale_{1.0f};
  float add_{0.0f};
  float min_{0};
  float max_{0};
};

}  // namespace esphome::vitotronic
