#include "vitotronic_sensor.h"

#include <cmath>

#include "esphome/core/log.h"

namespace esphome::vitotronic {

static const char *const TAG = "vitotronic.sensor";

void VitotronicSensor::dump_config() {
  LOG_SENSOR("", "Vitotronic Sensor", this);
  this->log_datapoint_(TAG);
}

void VitotronicSensor::on_data(const uint8_t *data, uint8_t len) {
  if (this->field_.end() > len || (this->has_status_ && this->status_.end() > len))
    return;
  if (this->has_status_ && this->status_.decode(data) != 0) {
    this->publish_state(NAN);
    return;
  }
  this->publish_state((float) this->field_.decode(data) * this->scale_ + this->add_);
}

void VitotronicSensor::on_unavailable() { this->publish_state(NAN); }

}  // namespace esphome::vitotronic
