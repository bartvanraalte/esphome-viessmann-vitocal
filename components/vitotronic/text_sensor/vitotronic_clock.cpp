#include "vitotronic_clock.h"

#ifdef USE_TIME

#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <ctime>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::vitotronic {

static const char *const TAG = "vitotronic.clock";

// At most one correction attempt in this period.
static constexpr uint32_t MIN_ATTEMPT_INTERVAL_MS = 20UL * 3600 * 1000;

void VitotronicClock::dump_config() {
  LOG_TEXT_SENSOR("", "Vitotronic Clock", this);
  this->log_datapoint_(TAG);
  ESP_LOGCONFIG(TAG, "  Max drift: %" PRIu32 " s", this->max_drift_);
}

void VitotronicClock::on_data(const uint8_t *data, uint8_t len) {
  ClockTime ctl;
  if (len != CLOCK_LENGTH || !decode_clock(data, ctl))
    return;
  char buf[24];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d", ctl.year, ctl.month, ctl.day, ctl.hour, ctl.minute,
           ctl.second);
  this->publish_state(buf);
  this->sync_(ctl);
}

void VitotronicClock::sync_(const ClockTime &ctl) {
  ESPTime now = this->time_->now();
  if (!now.is_valid())
    return;
  struct tm c = {};
  c.tm_year = ctl.year - 1900;
  c.tm_mon = ctl.month - 1;
  c.tm_mday = ctl.day;
  c.tm_hour = ctl.hour;
  c.tm_min = ctl.minute;
  c.tm_sec = ctl.second;
  struct tm loc = now.to_c_tm();
  // Both are local wall-clock times: give them the same DST flag so mktime() compares them as such.
  c.tm_isdst = loc.tm_isdst;
  const long drift = (long) (mktime(&c) - mktime(&loc));
  if (labs(drift) <= (long) this->max_drift_)
    return;
  // At most one attempt a day, and not in the minute's last seconds (the read-back compares up
  // to the minutes, so the minute must not roll over in between).
  const uint32_t ms = millis();
  if ((this->last_attempt_ != 0 && ms - this->last_attempt_ < MIN_ATTEMPT_INTERVAL_MS) || now.second >= 50)
    return;
  this->last_attempt_ = ms;
  // ESPTime counts weekdays from Sunday = 1, the controller from Monday = 0.
  const ClockTime set{now.year, now.month,  now.day_of_month, (now.day_of_week + 5) % 7,
                      now.hour, now.minute, now.second};
  uint8_t block[CLOCK_LENGTH];
  encode_clock(set, block);
  char label[48];
  snprintf(label, sizeof(label), "Controller clock (was %+lds)", drift);
  ESP_LOGI(TAG, "Controller clock is %+ld s off, setting it", drift);
  this->hub_->request_block_write(this, block, CLOCK_LENGTH, label, 7);
}

}  // namespace esphome::vitotronic

#endif  // USE_TIME
