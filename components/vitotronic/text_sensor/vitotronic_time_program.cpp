#include "vitotronic_time_program.h"

#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <vector>

#include "esphome/core/log.h"

namespace esphome::vitotronic {

static const char *const TAG = "vitotronic.time_program";

void VitotronicTimeProgram::init(Vitotronic *hub, uint16_t base) {
  this->hub_ = hub;
  this->base_ = base;
  for (uint8_t d = 0; d < SCHEDULE_DAYS; d++) {
    auto *day = new Day(this);  // NOLINT(cppcoreguidelines-owning-memory): lives as long as the node
    day->set_address(base + 8 * d);
    day->set_length(SCHEDULE_BLOCK);
    day->set_update_interval(this->interval_);
    hub->register_datapoint(day);
    this->days_[d] = day;
  }
}

void VitotronicTimeProgram::dump_config() {
  LOG_TEXT_SENSOR("", "Vitotronic Time Program", this);
  ESP_LOGCONFIG(TAG,
                "  Address: 0x%04X, %u day blocks of %u bytes, every %" PRIu32 " ms\n"
                "  Writable: %s\n"
                "  Levels: %u",
                this->base_, SCHEDULE_DAYS, SCHEDULE_BLOCK, this->interval_, YESNO(this->writable_),
                (unsigned) this->levels_.size());
}

bool VitotronicTimeProgram::is_complete() const {
  for (auto *day : this->days_) {
    if (!day->valid)
      return false;
  }
  return true;
}

void VitotronicTimeProgram::to_json(JsonObject obj) const {
  char addr[8];
  snprintf(addr, sizeof(addr), "0x%04X", this->base_);
  obj["address"] = addr;
  char name[ENTITY_NAME_BUF_SIZE];
  obj["name"] = this->get_name_to(name).c_str();
  obj["writable"] = this->writable_;
  JsonObject levels = obj["levels"].to<JsonObject>();
  for (auto &lv : this->levels_)
    levels[std::to_string(lv.first)] = lv.second;
  JsonArray days = obj["days"].to<JsonArray>();
  for (auto *day : this->days_) {
    if (!day->valid) {
      days.add(nullptr);
      continue;
    }
    JsonArray windows = days.add<JsonArray>();
    for (auto &w : schedule_decode(day->block)) {
      JsonArray a = windows.add<JsonArray>();
      a.add(w.start);
      a.add(w.end);
      a.add(w.level);
    }
  }
}

std::string VitotronicTimeProgram::request_day_write(int day, const std::string &spec) {
  if (!this->writable_)
    return "this programme is read-only";
  if (day < 0 || day >= SCHEDULE_DAYS)
    return "day must be 0 (Monday) .. 6 (Sunday)";
  Day *dp = this->days_[day];
  if (!dp->valid)
    return "programme not read from the controller yet";
  std::vector<TimeWindow> windows;
  std::string error = schedule_parse(spec, [this](uint8_t level) { return this->levels_.count(level) > 0; }, windows);
  if (!error.empty())
    return error;

  uint8_t block[SCHEDULE_BLOCK];
  schedule_encode(windows, schedule_filler(dp->block), block);
  char name[ENTITY_NAME_BUF_SIZE];
  std::string label = std::string(this->get_name_to(name).c_str()) + " " + SCHEDULE_DAY_NAMES[day];
  if (!this->hub_->request_block_write(dp, block, SCHEDULE_BLOCK, label))
    return this->hub_->last_write_message();
  return "";
}

void VitotronicTimeProgram::Day::on_data(const uint8_t *data, uint8_t len) {
  if (len != SCHEDULE_BLOCK)
    return;
  memcpy(this->block, data, SCHEDULE_BLOCK);
  this->valid = true;
  this->parent_->publish_summary_();
}

void VitotronicTimeProgram::publish_summary_() {
  if (!this->is_complete())
    return;
  // Consecutive days with the same programme share one entry: "Mon-Thu 04:00-06:00 Setpoint 2, ...".
  std::string out;
  uint8_t d = 0;
  while (d < SCHEDULE_DAYS) {
    uint8_t e = d;
    while (e + 1 < SCHEDULE_DAYS && memcmp(this->days_[e + 1]->block, this->days_[d]->block, SCHEDULE_BLOCK) == 0)
      e++;
    if (!out.empty())
      out += " | ";
    out += SCHEDULE_DAY_NAMES[d];
    if (e > d) {
      out += "-";
      out += SCHEDULE_DAY_NAMES[e];
    }
    bool any = false;
    for (auto &w : schedule_decode(this->days_[d]->block)) {
      char buf[48];
      auto it = this->levels_.find(w.level);
      snprintf(buf, sizeof(buf), "%s%02u:%02u-%02u:%02u %s", any ? ", " : " ", w.start / 60, w.start % 60, w.end / 60,
               w.end % 60, it != this->levels_.end() ? it->second.c_str() : "?");
      out += buf;
      any = true;
    }
    if (!any)
      out += " -";
    d = e + 1;
  }
  if (out.size() > 255)
    out = out.substr(0, 252) + "...";
  if (out != this->get_state())
    this->publish_state(out);
}

}  // namespace esphome::vitotronic
