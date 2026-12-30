#pragma once

#include "esphome/components/switch/switch.h"
#include "esphome/core/component.h"
#include "../codec.h"
#include "../vitotronic.h"

namespace esphome::vitotronic {

// An on/off setting. Never restored at boot: the controller's own state is the truth.
class VitotronicSwitch final : public Component, public switch_::Switch, public Datapoint {
 public:
  void dump_config() override;

  void set_hub(Vitotronic *hub) { this->hub_ = hub; }
  void set_field(FieldSpec field) { this->field_ = field; }
  void set_values(int32_t on_value, int32_t off_value) {
    this->on_value_ = on_value;
    this->off_value_ = off_value;
  }

  void on_data(const uint8_t *data, uint8_t len) override;
  void on_write_done(bool ok) override;

 protected:
  void write_state(bool state) override;

  Vitotronic *hub_{nullptr};
  FieldSpec field_;
  int32_t on_value_{1};
  int32_t off_value_{0};
};

// The global kill switch for all writes. Restored across reboots, OFF on first boot.
class WritesAllowedSwitch final : public Component, public switch_::Switch {
 public:
  void setup() override;
  void dump_config() override;

  void set_hub(Vitotronic *hub) { this->hub_ = hub; }

 protected:
  void write_state(bool state) override;

  Vitotronic *hub_{nullptr};
};

}  // namespace esphome::vitotronic
