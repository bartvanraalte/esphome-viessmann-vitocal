#include "vitotronic_number.h"

#include <cmath>

#include "esphome/core/log.h"

namespace esphome::vitotronic {

static const char *const TAG = "vitotronic.number";

void VitotronicNumber::dump_config() {
  LOG_NUMBER("", "Vitotronic Number", this);
  this->log_datapoint_(TAG);
  ESP_LOGCONFIG(TAG, "  Writable range: %.2f..%.2f", this->min_, this->max_);
}

void VitotronicNumber::on_data(const uint8_t *data, uint8_t len) {
  if (this->field_.end() <= len)
    this->publish_state((float) this->field_.decode(data) * this->scale_ + this->add_);
}

void VitotronicNumber::on_unavailable() { this->publish_state(NAN); }

void VitotronicNumber::on_write_done(bool ok) {
  if (!ok)
    this->publish_state(this->state);  // snap HA back to what the controller has
}

void VitotronicNumber::control(float value) {
  const float tolerance = std::fabs(this->scale_) / 2;
  if (std::isnan(value) || value < this->min_ - tolerance || value > this->max_ + tolerance) {
    ESP_LOGE(TAG, "%s: %.2f is outside %.2f..%.2f, refused", LOG_STR_ARG(this->get_log_name()), value, this->min_, this->max_);
    this->publish_state(this->state);
    return;
  }
  int64_t raw = std::llround((value - this->add_) / this->scale_);
  char name[ENTITY_NAME_BUF_SIZE];
  if (!this->hub_->request_write(this, this->field_, raw, this->get_name_to(name).c_str()))
    this->publish_state(this->state);
}

}  // namespace esphome::vitotronic
