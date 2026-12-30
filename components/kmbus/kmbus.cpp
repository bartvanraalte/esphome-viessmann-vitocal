#include "kmbus.h"

#include <cinttypes>

#include "esphome/components/uart/uart_component_esp_idf.h"
#include "esphome/core/alloc_helpers.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#ifdef USE_API
#include "esphome/components/api/api_server.h"
#endif

namespace esphome::kmbus {

static const char *const TAG = "kmbus";

// Above the main loop (1) and below WiFi/lwIP (18+), on the app core; it blocks on the UART nearly all the time.
static constexpr UBaseType_t TASK_PRIORITY = 15;
static constexpr uint32_t TASK_STACK = 4096;
static constexpr BaseType_t TASK_CORE = 1;
static constexpr size_t EVENT_QUEUE = 16;
// How long the task blocks on the UART at most, so a missing echo or a half frame is noticed.
static constexpr uint32_t TASK_WAKE_MS = 20;
// One byte at 1200 baud 8E1 (11 bits), rounded up; the echo of our reply may take this per byte plus some slack.
static constexpr uint32_t BYTE_MS = 10;
static constexpr uint32_t ECHO_SLACK_MS = 100;
// "Answering" stays on this long after our last reply; the master pings every few seconds.
static constexpr uint32_t ANSWERING_MS = 60000;
static constexpr uint32_t PUBLISH_INTERVAL_MS = 10000;
static constexpr uint32_t RATE_INTERVAL_MS = 60000;
// HA keeps at most 255 characters of a state; two long frames in hex are more.
static constexpr size_t MAX_TEXT = 255;

static const char *reply_str(Vitotrol::Reply reply) {
  switch (reply) {
    case Vitotrol::Reply::ID:
      return "ID";
    case Vitotrol::Reply::REGISTERS:
      return "registers";
    case Vitotrol::Reply::PONG:
      return "pong";
    case Vitotrol::Reply::ROOM_TEMPERATURE:
      return "room temperature";
    case Vitotrol::Reply::DESIRED_TEMPERATURE:
      return "desired temperature";
    default:
      return "none";
  }
}

// HA itself, not a log viewer: only HA subscribes to states.
static bool ha_connected() {
#ifdef USE_API
  return api::global_api_server != nullptr && api::global_api_server->is_connected_with_state_subscription();
#else
  return false;
#endif
}

void KMBus::setup() {
  this->port_ = static_cast<uart_port_t>(static_cast<uart::IDFUARTComponent *>(this->parent_)->get_hw_serial_number());
  this->events_ = xQueueCreate(EVENT_QUEUE, sizeof(Event));
  if (this->events_ == nullptr || xTaskCreatePinnedToCore(KMBus::task_entry_, "kmbus", TASK_STACK, this, TASK_PRIORITY,
                                                          &this->task_, TASK_CORE) != pdPASS) {
    ESP_LOGE(TAG, "%s: could not start the bus task", this->label_);
    this->mark_failed();
    return;
  }
  this->set_interval("publish", PUBLISH_INTERVAL_MS, [this]() { this->publish_(); });
  this->set_interval("rates", RATE_INTERVAL_MS, [this]() { this->publish_rates_(); });
}

// ---- Bus task -------------------------------------------------------------------------------------------------

void KMBus::task_entry_(void *arg) {
  auto *self = static_cast<KMBus *>(arg);
  self->running_ = true;
  self->run_task_();
  self->running_ = false;
  vTaskDelete(nullptr);
}

// Before a reboot (OTA, restart) the uart deletes its driver in its own on_shutdown(), which runs after ours: a task
// still blocked in uart_read_bytes() then aborts. So stop the task first and wait for it, at most two wake-ups.
void KMBus::on_shutdown() {
  if (this->task_ == nullptr)
    return;
  this->stop_ = true;
  const uint32_t start = millis();
  while (this->running_ && millis() - start < 2 * TASK_WAKE_MS + 20)
    delay(5);
  if (this->running_)
    ESP_LOGW(TAG, "%s: bus task did not stop", this->label_);
}

void KMBus::run_task_() {
  uint8_t byte;
  while (!this->stop_) {
    // The uart's rx_full_threshold is 1 byte at 1200 baud, so the driver hands over every byte as it arrives.
    const int n = uart_read_bytes(this->port_, &byte, 1, pdMS_TO_TICKS(TASK_WAKE_MS));
    uint32_t now = millis();
    if (n == 1) {
      this->on_byte_(byte, now);
      now = millis();  // on_byte_ may have answered, after the reply delay
    }
    this->check_echo_(now);
    this->reader_.expire(now);
    if (uint32_t dropped = this->reader_.take_dropped()) {
      this->unparsed_bytes_ += dropped;
      Event e{};
      e.kind = Event::UNPARSED;
      e.rx_len = static_cast<uint8_t>(this->reader_.last_dropped_len());
      std::memcpy(e.rx, this->reader_.last_dropped(), e.rx_len);
      this->post_(e);
    }
  }
}

void KMBus::on_byte_(uint8_t byte, uint32_t now) {
  if (this->echo_pos_ < this->echo_.len) {
    if (byte == this->echo_.data[this->echo_pos_]) {
      this->echo_pos_++;
      return;
    }
    // Not our own byte coming back: something else drove the bus while we talked. Give up on the echo and read
    // this byte as a normal one.
    Event e{};
    e.kind = Event::ECHO_MISMATCH;
    e.rx_len = static_cast<uint8_t>(this->echo_pos_ + 1);
    std::memcpy(e.rx, this->echo_.data, this->echo_pos_);
    e.rx[this->echo_pos_] = byte;
    e.tx_len = this->echo_.len;
    std::memcpy(e.tx, this->echo_.data, this->echo_.len);
    this->echo_errors_++;
    this->echo_pos_ = this->echo_.len;
    this->post_(e);
  }
  switch (this->reader_.feed(byte, now)) {
    case FrameReader::Result::FRAME:
      this->frames_++;
      this->on_frame_(now);
      break;
    case FrameReader::Result::CRC_ERROR: {
      this->crc_errors_++;
      Event e{};
      e.kind = Event::CRC_ERROR;
      e.rx_len = static_cast<uint8_t>(this->reader_.len());
      std::memcpy(e.rx, this->reader_.frame(), e.rx_len);
      this->post_(e);
      break;
    }
    default:
      break;
  }
}

void KMBus::on_frame_(uint32_t now) {
  Event e{};
  e.kind = Event::FRAME;
  e.rx_len = static_cast<uint8_t>(this->reader_.len());
  std::memcpy(e.rx, this->reader_.frame(), e.rx_len);
  const bool vitotrol = this->active_.load(), ea1 = this->ea1_active_.load();
  if (vitotrol || ea1) {
    Frame out;
    {
      LockGuard lock(this->mutex_);
      // Each role only answers frames to its own class and slot.
      if (vitotrol)
        e.reply = this->vitotrol_.reply(e.rx, e.rx_len, now, out);
      if (ea1 && out.len == 0 && e.reply != Vitotrol::Reply::WRITE)
        e.reply = this->ea1_.reply(e.rx, e.rx_len, out);
    }
    if (out.len > 0) {
      if (const uint32_t delay = this->reply_delay_ms_)
        vTaskDelay(pdMS_TO_TICKS(delay));
      uart_write_bytes(this->port_, out.data, out.len);
      if (this->echo_enabled_) {
        this->echo_ = out;
        this->echo_pos_ = 0;
        this->echo_sent_ms_ = millis();
      }
      this->replies_++;
      this->last_reply_ms_ = millis();
      e.tx_len = out.len;
      std::memcpy(e.tx, out.data, out.len);
    }
  }
  this->post_(e);
}

void KMBus::check_echo_(uint32_t now) {
  if (this->echo_pos_ >= this->echo_.len)
    return;
  if (static_cast<int32_t>(now - this->echo_sent_ms_) <=
      static_cast<int32_t>(this->echo_.len * BYTE_MS + ECHO_SLACK_MS))
    return;
  Event e{};
  e.kind = Event::ECHO_MISSING;
  e.rx_len = static_cast<uint8_t>(this->echo_pos_);
  std::memcpy(e.rx, this->echo_.data, this->echo_pos_);
  e.tx_len = this->echo_.len;
  std::memcpy(e.tx, this->echo_.data, this->echo_.len);
  this->echo_errors_++;
  this->echo_pos_ = this->echo_.len;
  this->post_(e);
}

void KMBus::post_(const Event &event) {
  if (xQueueSend(this->events_, &event, 0) != pdTRUE)
    this->events_lost_++;
}

// ---- Main loop ------------------------------------------------------------------------------------------------

void KMBus::loop() {
  const uint32_t now = millis();
  Event e;
  while (xQueueReceive(this->events_, &e, 0) == pdTRUE)
    this->log_event_(e);
  if (this->room_sensor_ != nullptr)
    this->update_vitotrol_(now);
}

// The fail-safe. A value counts as fresh while HA is connected and keeps it valid (HA only sends changes, so a
// steady temperature is fresh too); a sensor that goes unavailable in HA arrives here as NAN.
void KMBus::update_vitotrol_(uint32_t now) {
  const float room = this->room_sensor_->has_state() ? this->room_sensor_->state : NAN;
  const bool valid = Vitotrol::in_range(room);
  if (!std::isnan(room) && !valid) {
    if (!this->range_warned_)
      ESP_LOGW(TAG, "%s: room temperature %.1f °C is outside %.0f–%.0f °C, not sent", this->label_, room,
               Vitotrol::MIN_TEMPERATURE, Vitotrol::MAX_TEMPERATURE);
    this->range_warned_ = true;
  } else {
    this->range_warned_ = false;
  }
  if (valid && ha_connected()) {
    this->have_fresh_ = true;
    this->last_fresh_ms_ = now;
  }
  const bool fresh = this->have_fresh_ && now - this->last_fresh_ms_ < this->timeout_ms_;
  // Once stale, keep the age at the timeout: left alone it would wrap after 49.7 days and count as fresh again.
  if (this->have_fresh_ && !fresh)
    this->last_fresh_ms_ = now - this->timeout_ms_;

  // An invalid value keeps the last valid one, until the timeout silences us.
  if (valid && room != this->room_in_) {
    this->room_in_ = room;
    LockGuard lock(this->mutex_);
    this->vitotrol_.set_room_temperature(room);
  }
  if (this->desired_sensor_ != nullptr && this->desired_sensor_->has_state()) {
    const float desired = this->desired_sensor_->state;
    if (Vitotrol::in_range(desired) && desired != this->desired_in_) {
      this->desired_in_ = desired;
      LockGuard lock(this->mutex_);
      this->vitotrol_.set_desired_temperature(desired);
    }
  }

  const bool active = this->transmit_ && this->respond_ && fresh;
  if (active == this->active_.load())
    return;
  if (active) {
    {
      LockGuard lock(this->mutex_);
      this->vitotrol_.resend();
    }
    this->answered_since_active_ = false;
    ESP_LOGI(TAG, "%s: answering as Vitotrol (slot %u), room temperature %.1f °C", this->label_, this->vitotrol_.slot(),
             this->room_in_);
  } else {
    ESP_LOGW(TAG, "%s: stopped answering: %s", this->label_, this->status_());
  }
  this->active_.store(active);
  this->publish_();
}

void KMBus::set_ea1_respond(bool respond) {
  const bool active = respond && this->transmit_ && this->ea1_configured_;
  if (active == this->ea1_active_.load())
    return;
  this->ea1_active_.store(active);
  if (active) {
    ESP_LOGI(TAG, "%s: answering as EA1 (slot 0x%02X)", this->label_, this->ea1_.slot());
    this->log_ea1_registers_();
  } else {
    ESP_LOGW(TAG, "%s: stopped answering as EA1", this->label_);
  }
}

void KMBus::log_ea1_registers_() {
  uint8_t id[8];
  {
    LockGuard lock(this->mutex_);
    for (uint8_t i = 0; i < 8; i++)
      id[i] = this->ea1_.get_register(0xF8 + i);
  }
  char hex[format_hex_pretty_size(8)];
  ESP_LOGI(TAG, "%s: EA1 registers F8-FF: %s", this->label_, format_hex_pretty_to(hex, id, 8, ' '));
}

void KMBus::log_event_(const Event &e) {
  char rx[format_hex_pretty_size(MAX_FRAME)];
  char tx[format_hex_pretty_size(MAX_FRAME)];
  format_hex_pretty_to(rx, e.rx, e.rx_len, ' ');
  format_hex_pretty_to(tx, e.tx, e.tx_len, ' ');
  switch (e.kind) {
    case Event::CRC_ERROR:
      ESP_LOGW(TAG, "%s: CRC error (%u): %s", this->label_, e.rx_len, rx);
      return;
    case Event::ECHO_MISMATCH:
      ESP_LOGW(TAG, "%s: echo differs from what we sent (collision?): sent %s, heard %s", this->label_, tx, rx);
      return;
    case Event::ECHO_MISSING:
      ESP_LOGW(TAG, "%s: no (complete) echo of our reply: sent %s, heard %s", this->label_, tx, rx);
      return;
    case Event::UNPARSED:
      ESP_LOGD(TAG, "%s: unparsed (%u): %s", this->label_, e.rx_len, rx);
      return;
    case Event::FRAME:
      break;
  }

  const bool for_us = e.rx[POS_SA] == CLASS_MASTER && e.rx[POS_DA] == Vitotrol::CLASS &&
                      e.rx[POS_DSL] == this->vitotrol_.slot() && this->room_sensor_ != nullptr;
  if (e.tx_len > 0) {
    this->last_poll_ = std::string(rx) + " -> " + tx;
    if (this->last_poll_.size() > MAX_TEXT)
      this->last_poll_.resize(MAX_TEXT);
    this->last_poll_dirty_ = true;
    // Pongs are the steady state; everything else, and the first exchange after we start, at INFO.
    if (e.reply == Vitotrol::Reply::PONG && this->answered_since_active_) {
      ESP_LOGD(TAG, "%s: %s -> %s (%s)", this->label_, rx, tx, reply_str(e.reply));
    } else {
      ESP_LOGI(TAG, "%s: %s -> %s (%s)", this->label_, rx, tx, reply_str(e.reply));
    }
    this->answered_since_active_ = true;
  } else if (for_us && e.reply == Vitotrol::Reply::WRITE) {
    ESP_LOGD(TAG, "%s: %s (write, no answer expected)", this->label_, rx);
  } else if (for_us) {
    ESP_LOGD(TAG, "%s: %s, not answered (%s)", this->label_, rx, this->status_());
    this->last_poll_ = std::string(rx) + " -> (none)";
    this->last_poll_dirty_ = true;
  } else {
    ESP_LOGD(TAG, "%s: bus %s", this->label_, rx);
  }

  // Tables the master writes carry their data XOR 0xAA; show them decoded.
  if (e.rx[POS_SA] == CLASS_MASTER && e.rx[POS_CMD] == CMD_TABLE && e.rx_len > MIN_FRAME + 1) {
    uint8_t data[MAX_FRAME];
    const size_t n = e.rx_len - MIN_FRAME - 1;
    for (size_t i = 0; i < n; i++)
      data[i] = e.rx[HEADER + 1 + i] ^ DATA_XOR;
    char hex[format_hex_pretty_size(MAX_FRAME)];
    ESP_LOGD(TAG, "%s:   table 0x%02X to class 0x%02X slot %u, decoded: %s", this->label_, e.rx[HEADER], e.rx[POS_DA],
             e.rx[POS_DSL], format_hex_pretty_to(hex, data, n, ' '));
  }
}

const char *KMBus::status_() const {
  if (!this->transmit_ || this->room_sensor_ == nullptr)
    return "Receive only";
  if (!this->respond_)
    return "Off";
  if (!this->have_fresh_)
    return "Silent: no room temperature from HA";
  if (millis() - this->last_fresh_ms_ >= this->timeout_ms_)
    return "Silent: room temperature stale";
  const uint32_t last = this->last_reply_ms_.load();
  if (this->replies_.load() > 0 && millis() - last < ANSWERING_MS)
    return "Answering";
  return "Waiting for the master";
}

void KMBus::publish_() {
  const bool answering =
      this->active_.load() && this->replies_.load() > 0 && millis() - this->last_reply_ms_.load() < ANSWERING_MS;
  if (this->crc_errors_sensor_ != nullptr && this->crc_errors_sensor_->get_raw_state() != this->crc_errors_.load())
    this->crc_errors_sensor_->publish_state(this->crc_errors_.load());
  if (this->echo_errors_sensor_ != nullptr && this->echo_errors_sensor_->get_raw_state() != this->echo_errors_.load())
    this->echo_errors_sensor_->publish_state(this->echo_errors_.load());
  if (this->unparsed_bytes_sensor_ != nullptr &&
      this->unparsed_bytes_sensor_->get_raw_state() != this->unparsed_bytes_.load())
    this->unparsed_bytes_sensor_->publish_state(this->unparsed_bytes_.load());
  if (this->room_temperature_sent_sensor_ != nullptr) {
    float sent;
    {
      LockGuard lock(this->mutex_);
      sent = this->active_.load() ? this->vitotrol_.room_temperature() : NAN;
    }
    const float old = this->room_temperature_sent_sensor_->get_raw_state();
    const bool same = std::isnan(sent) ? std::isnan(old) : sent == old;
    if (!same || !this->room_temperature_sent_sensor_->has_state())
      this->room_temperature_sent_sensor_->publish_state(sent);
  }
#ifdef USE_BINARY_SENSOR
  if (this->answering_binary_sensor_ != nullptr)
    this->answering_binary_sensor_->publish_state(answering);
#endif
#ifdef USE_TEXT_SENSOR
  if (this->status_text_sensor_ != nullptr && this->status_text_sensor_->state != this->status_())
    this->status_text_sensor_->publish_state(this->status_());
#endif
  if (uint32_t lost = this->events_lost_.exchange(0))
    ESP_LOGW(TAG, "%s: %" PRIu32 " bus events not logged (queue full)", this->label_, lost);
}

void KMBus::publish_rates_() {
  const uint32_t frames = this->frames_.load(), replies = this->replies_.load();
  if (this->frames_per_minute_sensor_ != nullptr)
    this->frames_per_minute_sensor_->publish_state((frames - this->frames_prev_) * 60000.0f / RATE_INTERVAL_MS);
  if (this->replies_per_minute_sensor_ != nullptr)
    this->replies_per_minute_sensor_->publish_state((replies - this->replies_prev_) * 60000.0f / RATE_INTERVAL_MS);
  this->frames_prev_ = frames;
  this->replies_prev_ = replies;
#ifdef USE_TEXT_SENSOR
  if (this->last_poll_text_sensor_ != nullptr && this->last_poll_dirty_ &&
      this->last_poll_text_sensor_->state != this->last_poll_)
    this->last_poll_text_sensor_->publish_state(this->last_poll_);
#endif
  this->last_poll_dirty_ = false;
}

void KMBus::dump_config() {
  ESP_LOGCONFIG(TAG,
                "KM-BUS '%s':\n"
                "  UART port: %d\n"
                "  Transmit: %s\n"
                "  Reply delay: %" PRIu32 " ms\n"
                "  Echo filter: %s",
                this->label_, (int) this->port_, YESNO(this->transmit_), this->reply_delay_ms_,
                YESNO(this->echo_enabled_));
  if (this->room_sensor_ != nullptr) {
    ESP_LOGCONFIG(TAG,
                  "  Vitotrol 200-A: slot %u\n"
                  "    Timeout without a fresh room temperature: %" PRIu32 " s\n"
                  "    Desired temperature: %s",
                  this->vitotrol_.slot(), this->timeout_ms_ / 1000, YESNO(this->desired_sensor_ != nullptr));
  }
  if (this->ea1_configured_)
    ESP_LOGCONFIG(TAG, "  EA1: slot 0x%02X, answering: %s", this->ea1_.slot(), YESNO(this->ea1_active_.load()));
  LOG_SENSOR("  ", "Frames per minute", this->frames_per_minute_sensor_);
  LOG_SENSOR("  ", "Replies per minute", this->replies_per_minute_sensor_);
  LOG_SENSOR("  ", "CRC errors", this->crc_errors_sensor_);
  LOG_SENSOR("  ", "Echo errors", this->echo_errors_sensor_);
  LOG_SENSOR("  ", "Unparsed bytes", this->unparsed_bytes_sensor_);
  LOG_SENSOR("  ", "Room temperature sent", this->room_temperature_sent_sensor_);
#ifdef USE_BINARY_SENSOR
  LOG_BINARY_SENSOR("  ", "Answering", this->answering_binary_sensor_);
#endif
#ifdef USE_TEXT_SENSOR
  LOG_TEXT_SENSOR("  ", "Status", this->status_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Last poll", this->last_poll_text_sensor_);
#endif
}

}  // namespace esphome::kmbus
