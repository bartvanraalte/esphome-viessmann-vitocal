#include "vitotronic_switch.h"

#include <cinttypes>

#include "esphome/core/log.h"

namespace esphome::vitotronic {

static const char *const TAG = "vitotronic.switch";

void VitotronicSwitch::dump_config() {
  LOG_SWITCH("", "Vitotronic Switch", this);
  this->log_datapoint_(TAG);
  ESP_LOGCONFIG(TAG, "  On value: %" PRId32 ", off value: %" PRId32, this->on_value_, this->off_value_);
}

void VitotronicSwitch::on_data(const uint8_t *data, uint8_t len) {
  if (this->field_.end() <= len)
    this->publish_state(this->field_.decode(data) == this->on_value_);
}

void VitotronicSwitch::on_write_done(bool ok) {
  if (!ok)
    this->publish_state(this->state);
}

void VitotronicSwitch::write_state(bool state) {
  char name[ENTITY_NAME_BUF_SIZE];
  if (!this->hub_->request_write(this, this->field_, state ? this->on_value_ : this->off_value_,
                                 this->get_name_to(name).c_str()))
    this->publish_state(this->state);
}

void WritesAllowedSwitch::setup() {
  bool state = this->get_initial_state_with_restore_mode().value_or(false);
  this->hub_->set_writes_enabled(state);
  this->publish_state(state);
}

void WritesAllowedSwitch::dump_config() { LOG_SWITCH("", "Vitotronic Writes Allowed Switch", this); }

void WritesAllowedSwitch::write_state(bool state) {
  this->hub_->set_writes_enabled(state);
  this->publish_state(state);
}

}  // namespace esphome::vitotronic
