#include "modbus_sniffer.h"

#include <algorithm>
#include <cinttypes>
#include <cstring>

#include "esphome/core/alloc_helpers.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::modbus_sniffer {

static const char *const TAG = "modbus_sniffer";

static constexpr uint32_t COUNTER_INTERVAL_MS = 60000;
// Bytes of a frame that fit in a text sensor ("XX " each, HA keeps 255 characters).
static constexpr size_t TEXT_BYTES = 85;

void ModbusSniffer::setup() {
  this->set_interval("counters", COUNTER_INTERVAL_MS, [this]() { this->publish_counters_(); });
}

void ModbusSniffer::add_register(uint16_t reg) {
  auto it = std::lower_bound(this->kept_.begin(), this->kept_.end(), reg,
                             [](const Kept &k, uint16_t r) { return k.reg < r; });
  if (it == this->kept_.end() || it->reg != reg)
    this->kept_.insert(it, {reg, 0, 0});
}

ModbusSniffer::Kept *ModbusSniffer::find_(uint16_t reg) {
  auto it = std::lower_bound(this->kept_.begin(), this->kept_.end(), reg,
                             [](const Kept &k, uint16_t r) { return k.reg < r; });
  return it != this->kept_.end() && it->reg == reg ? &*it : nullptr;
}

const ModbusSniffer::Kept *ModbusSniffer::find_(uint16_t reg) const {
  return const_cast<ModbusSniffer *>(this)->find_(reg);
}

optional<uint16_t> ModbusSniffer::get_register(uint16_t reg) const {
  const Kept *k = this->find_(reg);
  if (k == nullptr || k->seen_ms == 0 || millis() - k->seen_ms >= this->timeout_ms_)
    return {};
  return k->value;
}

void ModbusSniffer::loop() {
  uint8_t chunk[128];
  while (size_t avail = this->available()) {
    const size_t n = std::min({avail, sizeof(chunk), this->splitter_.space()});
    if (n == 0 || !this->read_array(chunk, n))
      break;
    this->splitter_.feed(chunk, n);
    const uint32_t now = millis();
    size_t len;
    while (const uint8_t *frame = this->splitter_.next(len, this->unparsed_bytes_))
      this->on_frame_(frame, len, now);
  }
}

void ModbusSniffer::on_frame_(const uint8_t *frame, size_t len, uint32_t now) {
  if (frame[0] != this->address_) {
    this->other_frames_++;
    char hex[format_hex_pretty_size(MAX_FRAME)];
    format_hex_pretty_to(hex, frame, len, ' ');
    ESP_LOGI(TAG, "address %u (%u): %s", frame[0], (unsigned) len, hex);
#ifdef USE_TEXT_SENSOR
    // HA keeps at most 255 characters of a state: the first 85 bytes.
    if (this->last_other_frame_text_sensor_ != nullptr) {
      const std::string shown(hex, std::min<size_t>(std::strlen(hex), 3 * TEXT_BYTES - 1));
      if (this->last_other_frame_text_sensor_->state != shown)
        this->last_other_frame_text_sensor_->publish_state(shown);
    }
#endif
    return;
  }
  this->frames_++;
  this->reads_.feed(frame, len, now, [this, now](uint16_t reg, uint16_t value) {
    if (Kept *k = this->find_(reg)) {
      k->value = value;
      k->seen_ms = now == 0 ? 1 : now;
    }
  });
  if (this->log_frames_) {
    char hex[format_hex_pretty_size(MAX_FRAME)];
    ESP_LOGD(TAG, "address %u (%u): %s", frame[0], (unsigned) len, format_hex_pretty_to(hex, frame, len, ' '));
  } else {
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
    char hex[format_hex_pretty_size(MAX_FRAME)];
    ESP_LOGV(TAG, "address %u (%u): %s", frame[0], (unsigned) len, format_hex_pretty_to(hex, frame, len, ' '));
#endif
  }
}

void ModbusSniffer::update() {
  // Forget values past the timeout, so a value that is never read again can't come back when millis() wraps.
  const uint32_t now = millis();
  for (auto &k : this->kept_) {
    if (k.seen_ms != 0 && now - k.seen_ms >= this->timeout_ms_)
      k.seen_ms = 0;
  }
#ifdef USE_SENSOR
  for (const auto &rs : this->register_sensors_) {
    const optional<uint16_t> raw = this->get_register(rs.reg);
    float value = NAN;
    if (raw.has_value())
      value = rs.type == ValueType::S_WORD ? static_cast<int16_t>(*raw) : *raw;
    rs.sensor->publish_state(value);
  }
#endif
}

void ModbusSniffer::publish_counters_() {
#ifdef USE_SENSOR
  if (this->frames_sensor_ != nullptr)
    this->frames_sensor_->publish_state(this->frames_);
  if (this->other_frames_sensor_ != nullptr)
    this->other_frames_sensor_->publish_state(this->other_frames_);
  if (this->unparsed_bytes_sensor_ != nullptr)
    this->unparsed_bytes_sensor_->publish_state(this->unparsed_bytes_);
#endif
}

void ModbusSniffer::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Modbus sniffer:\n"
                "  Server address: %u\n"
                "  Registers kept: %u\n"
                "  Timeout: %" PRIu32 " s",
                this->address_, (unsigned) this->kept_.size(), this->timeout_ms_ / 1000);
  LOG_UPDATE_INTERVAL(this);
#ifdef USE_SENSOR
  LOG_SENSOR("  ", "Frames", this->frames_sensor_);
  LOG_SENSOR("  ", "Other frames", this->other_frames_sensor_);
  LOG_SENSOR("  ", "Unparsed bytes", this->unparsed_bytes_sensor_);
  for (const auto &rs : this->register_sensors_)
    LOG_SENSOR("  ", "Register", rs.sensor);
#endif
#ifdef USE_TEXT_SENSOR
  LOG_TEXT_SENSOR("  ", "Last other frame", this->last_other_frame_text_sensor_);
#endif
}

}  // namespace esphome::modbus_sniffer
