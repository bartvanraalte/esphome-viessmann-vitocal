#include "vitotronic_text_sensor.h"

#include <cstdio>

#include "esphome/core/log.h"

namespace esphome::vitotronic {

static const char *const TAG = "vitotronic.text_sensor";

void VitotronicTextSensor::dump_config() {
  LOG_TEXT_SENSOR("", "Vitotronic Text Sensor", this);
  this->log_datapoint_(TAG);
}

void VitotronicTextSensor::on_data(const uint8_t *data, uint8_t len) {
  char buf[3 * P300_MAX_DATA + 16];
  if (this->text_type_ == TextType::ENUM) {
    if (this->field_.end() > len)
      return;
    int64_t value = this->field_.decode(data);
    for (auto &opt : this->options_) {
      if (opt.first == value) {
        this->publish_state(opt.second);
        return;
      }
    }
    snprintf(buf, sizeof(buf), "Unknown (%lld)", (long long) value);
    this->publish_state(buf);
    return;
  }
  size_t pos = 0;
  for (uint8_t i = 0; i < len; i++)
    pos += snprintf(buf + pos, sizeof(buf) - pos, i == 0 ? "%02X" : " %02X", data[i]);
  this->publish_state(buf);
}

}  // namespace esphome::vitotronic
