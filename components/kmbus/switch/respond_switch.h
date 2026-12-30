#pragma once

#include "../kmbus.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::kmbus {

// Lets HA silence the emulated Vitotrol by hand (restore procedure, fail-safe test).
class RespondSwitch : public switch_::Switch, public Component, public Parented<KMBus> {
 public:
  void setup() override {
    optional<bool> initial = this->get_initial_state_with_restore_mode();
    this->write_state(initial.has_value() && *initial);
  }
  void dump_config() override;

 protected:
  void write_state(bool state) override {
    this->parent_->set_respond(state);
    this->publish_state(state);
  }
};

// Lets HA switch the EA1 role on and off (kmbus ea1:).
class Ea1RespondSwitch : public switch_::Switch, public Component, public Parented<KMBus> {
 public:
  void setup() override {
    optional<bool> initial = this->get_initial_state_with_restore_mode();
    this->write_state(initial.has_value() && *initial);
  }
  void dump_config() override;

 protected:
  void write_state(bool state) override {
    this->parent_->set_ea1_respond(state);
    this->publish_state(state);
  }
};

}  // namespace esphome::kmbus
