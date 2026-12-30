#pragma once

#include <map>
#include <string>

#include "esphome/components/json/json_util.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"
#include "../schedule.h"
#include "../vitotronic.h"

namespace esphome::vitotronic {

// A weekly programme (switching times, see schedule.h), e.g. 0x92E0 for DHW: seven day blocks
// read as separate datapoints. The state is a one-line summary; the full programme and writes go
// through to_json() and request_day_write(), used by the node's API actions.
class VitotronicTimeProgram final : public Component, public text_sensor::TextSensor {
 public:
  void dump_config() override;

  // From update_interval (cg.register_component emits it, before init()).
  void set_update_interval(uint32_t interval_ms) { this->interval_ = interval_ms; }
  // Registers the seven day blocks from `base` on with the hub.
  void init(Vitotronic *hub, uint16_t base);
  void set_writable(bool writable) { this->writable_ = writable; }
  void add_level(uint8_t level, const char *name) { this->levels_[level] = name; }

  bool is_complete() const;

  // Current programme for the card: {"address", "name", "writable", "levels": {n: name},
  // "days": [[[start, end, level], ...] x 7]}; a day that has not been read yet is null.
  void to_json(JsonObject obj) const;

  // Validates `spec` ("HH:MM-HH:MM=L, ...", empty = no windows) and hands the new block to the
  // hub's guarded write. Returns an empty string when the write was queued (or nothing changes),
  // otherwise why it was refused.
  std::string request_day_write(int day, const std::string &spec);

 protected:
  class Day : public Datapoint {
   public:
    explicit Day(VitotronicTimeProgram *parent) : parent_(parent) {}
    void on_data(const uint8_t *data, uint8_t len) override;
    uint8_t block[SCHEDULE_BLOCK]{};
    bool valid{false};

   protected:
    VitotronicTimeProgram *parent_;
  };

  void publish_summary_();

  Vitotronic *hub_{nullptr};
  uint16_t base_{0};
  uint32_t interval_{600000};
  bool writable_{false};
  Day *days_[SCHEDULE_DAYS]{};
  std::map<uint8_t, std::string> levels_;
};

}  // namespace esphome::vitotronic
