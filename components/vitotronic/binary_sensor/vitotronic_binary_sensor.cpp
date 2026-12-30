#include "vitotronic_binary_sensor.h"

#include "esphome/core/log.h"

namespace esphome::vitotronic {

static const char *const TAG = "vitotronic.binary_sensor";

void VitotronicBinarySensor::dump_config() {
  LOG_BINARY_SENSOR("", "Vitotronic Binary Sensor", this);
  this->log_datapoint_(TAG);
}

void VitotronicBinarySensor::on_data(const uint8_t *data, uint8_t len) {
  if (this->field_.end() <= len)
    this->publish_state(this->field_.decode(data) != 0);
}

}  // namespace esphome::vitotronic
