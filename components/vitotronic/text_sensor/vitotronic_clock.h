#pragma once

#include "esphome/core/defines.h"

// Only `type: clock` needs a time source; a configuration without one has no time component to include.
#ifdef USE_TIME

#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/time/real_time_clock.h"
#include "esphome/core/component.h"
#include "../codec.h"
#include "../vitotronic.h"

namespace esphome::vitotronic {

// The controller's clock (0x08E0, see ClockTime in codec.h), shown as "YYYY-MM-DD HH:MM:SS".
// Without a Vitoconnect nothing sets it, so when it is read (once a day, see
// check_now()) and is more than max_drift off the given time source, it is set again. The
// controller switches daylight saving time itself, so this only corrects drift: a few seconds a
// week, i.e. a write every month or so.
class VitotronicClock final : public Component, public text_sensor::TextSensor, public Datapoint {
 public:
  void dump_config() override;

  void set_hub(Vitotronic *hub) { this->hub_ = hub; }
  void set_time(time::RealTimeClock *time) { this->time_ = time; }
  void set_max_drift(uint32_t seconds) { this->max_drift_ = seconds; }

  // Reads the clock now (and corrects it if needed), instead of waiting for the interval.
  void check_now() { this->hub_->request_read(this); }

  void on_data(const uint8_t *data, uint8_t len) override;

 protected:
  void sync_(const ClockTime &ctl);

  Vitotronic *hub_{nullptr};
  time::RealTimeClock *time_{nullptr};
  uint32_t max_drift_{60};
  uint32_t last_attempt_{0};
};

}  // namespace esphome::vitotronic

#endif  // USE_TIME
