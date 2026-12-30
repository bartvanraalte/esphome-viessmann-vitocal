#include "vitotronic_select.h"

#include "esphome/core/log.h"

namespace esphome::vitotronic {

static const char *const TAG = "vitotronic.select";

void VitotronicSelect::dump_config() {
  LOG_SELECT("", "Vitotronic Select", this);
  this->log_datapoint_(TAG);
}

void VitotronicSelect::on_data(const uint8_t *data, uint8_t len) {
  if (this->field_.end() > len)
    return;
  int64_t value = this->field_.decode(data);
  for (size_t i = 0; i < this->values_.size(); i++) {
    if (this->values_[i] == value) {
      this->publish_state(i);
      return;
    }
  }
  ESP_LOGW(TAG, "%s: controller reports unlisted value %lld", LOG_STR_ARG(this->get_log_name()), (long long) value);
}

void VitotronicSelect::on_write_done(bool ok) {
  if (!ok)
    this->restore_();
}

void VitotronicSelect::control(size_t index) {
  if (index >= this->values_.size())
    return;
  char name[ENTITY_NAME_BUF_SIZE];
  if (!this->hub_->request_write(this, this->field_, this->values_[index], this->get_name_to(name).c_str()))
    this->restore_();
}

void VitotronicSelect::restore_() {
  if (this->has_state())
    this->publish_state(this->active_index().value());
}

}  // namespace esphome::vitotronic
