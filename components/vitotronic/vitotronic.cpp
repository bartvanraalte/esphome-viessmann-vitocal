#include "vitotronic.h"

#include <algorithm>
#include <cinttypes>
#include <cstring>

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::vitotronic {

static const char *const TAG = "vitotronic";

static constexpr uint16_t IDENTITY_ADDRESS = 0x00F8;
static constexpr uint8_t IDENTITY_LENGTH = 4;

// While the link is down we only listen: the controller sends ENQ every ~2 s in KW mode. Two ENQs
// spaced like that prove its normal firmware runs; anything we send earlier can land in its boot
// window, and the WO1C then sometimes stays in its boot loader until the ESP goes quiet.
static constexpr uint32_t ENQ_MIN_GAP_MS = 1000;
static constexpr uint32_t ENQ_MAX_GAP_MS = 4000;
static constexpr uint32_t LINK_LOST_MS = 10000;
// A controller left in P300 mode (e.g. after our own reboot) stays silent; one EOT forces KW mode.
// After our boot that probe comes soon; once a probe went unanswered (controller off) only rarely.
static constexpr uint32_t BOOT_PROBE_MS = 30000;
static constexpr uint32_t QUIET_PROBE_MS = 10 * 60 * 1000;
static constexpr uint32_t SYNC_ACK_TIMEOUT_MS = 1000;
static constexpr uint32_t ACK_TIMEOUT_MS = 1000;
static constexpr uint32_t RESPONSE_TIMEOUT_MS = 1500;
static constexpr uint32_t INTER_REQUEST_GAP_MS = 20;
static constexpr uint8_t ERRORS_BEFORE_RESET = 3;

static std::string to_hex(const uint8_t *data, uint8_t len) {
  std::string out;
  out.reserve(len * 3);
  char buf[4];
  for (uint8_t i = 0; i < len; i++) {
    snprintf(buf, sizeof(buf), i == 0 ? "%02X" : " %02X", data[i]);
    out += buf;
  }
  return out;
}

void Datapoint::log_datapoint_(const char *tag) const {
  ESP_LOGCONFIG(tag, "  Address: 0x%04X, length %u, every %" PRIu32 " ms", this->address_, this->length_,
                this->interval_);
}

void Vitotronic::setup() {
  // Drop whatever is still in the UART buffer from before boot.
  uint8_t b;
  while (this->available())
    this->read_byte(&b);
  this->group_datapoints_();
  this->start_listen_();
  this->probe_after_ = BOOT_PROBE_MS;
}

void Vitotronic::group_datapoints_() {
  for (size_t i = 0; i < this->datapoints_.size(); i++) {
    Datapoint *dp = this->datapoints_[i];
    for (size_t j = 0; j < i; j++) {
      Datapoint *other = this->datapoints_[j];
      if (other->leader_ == nullptr && other->address_ == dp->address_ && other->length_ == dp->length_) {
        dp->leader_ = other;
        other->followers_.push_back(dp);
        other->interval_ = std::min(other->interval_, dp->interval_);
        break;
      }
    }
  }
}

void Vitotronic::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Vitotronic (Optolink P300):\n"
                "  Expected device id: 0x%04X\n"
                "  Writes allowed: %s\n"
                "  Min write interval: %" PRIu32 " ms per address\n"
                "  Max writes per day: %u\n"
                "  Datapoints: %u",
                this->expected_device_id_, YESNO(this->writes_enabled_), this->min_write_interval_,
                this->max_writes_per_day_, (unsigned) this->datapoints_.size());
  for (auto *dp : this->datapoints_) {
    if (dp->leader_ == nullptr)
      ESP_LOGCONFIG(TAG, "    0x%04X len %u every %" PRIu32 " ms (%u entities)", dp->address_, dp->length_,
                    dp->interval_, (unsigned) dp->followers_.size() + 1);
  }
#ifdef USE_BINARY_SENSOR
  LOG_BINARY_SENSOR("  ", "Connected", this->connected_binary_sensor_);
#endif
#ifdef USE_TEXT_SENSOR
  LOG_TEXT_SENSOR("  ", "Device info", this->device_info_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Last write", this->last_write_text_sensor_);
#endif
}

void Vitotronic::set_state_(LinkState state) {
  this->state_ = state;
  this->state_since_ = millis();
}

void Vitotronic::start_reset_() {
  ESP_LOGD(TAG, "Resetting link (EOT)");
  this->write_byte(P300_EOT);
  this->start_listen_();
  this->probe_after_ = QUIET_PROBE_MS;
}

void Vitotronic::start_listen_() {
  this->identified_ = false;
  this->identity_ok_ = false;
  this->enq_seen_ = false;
  this->set_state_(LinkState::WAIT_ENQ);
}

void Vitotronic::start_sync_() {
  this->write_array(P300_SYNC, sizeof(P300_SYNC));
  this->set_state_(LinkState::WAIT_SYNC_ACK);
}

void Vitotronic::set_connected_(bool connected) {
  if (connected == this->connected_ && this->was_connected_)
    return;
  this->connected_ = connected;
  this->was_connected_ = true;
  if (connected) {
    ESP_LOGI(TAG, "Optolink connected");
  } else {
    ESP_LOGW(TAG, "Optolink disconnected");
    for (auto *dp : this->datapoints_)
      dp->on_unavailable();
    if (this->raw_state_ == RawState::PENDING)
      this->fail_raw_request_("lost connection to controller");
    if (this->write_active_ && this->job_ == Job::NONE)
      this->finish_write_(false, "lost connection to controller");
  }
#ifdef USE_BINARY_SENSOR
  if (this->connected_binary_sensor_ != nullptr)
    this->connected_binary_sensor_->publish_state(connected);
#endif
}

void Vitotronic::loop() {
  uint8_t byte;
  while (this->available() && this->read_byte(&byte))
    this->handle_byte_(byte);

  const uint32_t now = millis();
  const uint32_t elapsed = now - this->state_since_;
  switch (this->state_) {
    case LinkState::RESET:
      this->start_reset_();
      break;
    case LinkState::WAIT_ENQ:
      if (elapsed > LINK_LOST_MS)
        this->set_connected_(false);
      if (elapsed > this->probe_after_) {
        ESP_LOGD(TAG, "Controller silent for %" PRIu32 " s, probing", elapsed / 1000);
        this->start_reset_();
      }
      break;
    case LinkState::WAIT_SYNC_ACK:
      if (elapsed > SYNC_ACK_TIMEOUT_MS) {
        ESP_LOGD(TAG, "No ACK on sync, waiting for the controller");
        this->start_listen_();
      }
      break;
    case LinkState::IDLE:
      if (now - this->last_tx_done_ >= INTER_REQUEST_GAP_MS)
        this->start_next_job_();
      break;
    case LinkState::WAIT_ACK:
      if (elapsed > ACK_TIMEOUT_MS)
        this->job_failed_("no ACK");
      break;
    case LinkState::WAIT_RESPONSE:
      if (elapsed > RESPONSE_TIMEOUT_MS)
        this->job_failed_("response timeout");
      break;
  }
}

void Vitotronic::handle_byte_(uint8_t byte) {
  switch (this->state_) {
    case LinkState::WAIT_ENQ:
      if (byte == P300_ENQ) {
        const uint32_t now = millis();
        const uint32_t gap = now - this->last_enq_;
        if (this->enq_seen_ && gap >= ENQ_MIN_GAP_MS && gap <= ENQ_MAX_GAP_MS) {
          this->start_sync_();
        } else {
          this->enq_seen_ = true;
          this->last_enq_ = now;
        }
      }
      break;
    case LinkState::WAIT_SYNC_ACK:
      if (byte == P300_ACK) {
        ESP_LOGD(TAG, "P300 link established");
        this->consecutive_errors_ = 0;
        this->set_state_(LinkState::IDLE);
      } else if (byte == P300_ENQ) {
        // Still in KW mode; answer the ENQ with another sync.
        this->start_sync_();
      }
      break;
    case LinkState::IDLE:
      // The controller only talks unprompted when it has fallen back to KW mode.
      if (byte == P300_ENQ) {
        ESP_LOGD(TAG, "Controller fell back to KW mode, resyncing");
        this->start_sync_();
      }
      break;
    case LinkState::WAIT_ACK:
      if (byte == P300_ACK) {
        this->reader_.reset();
        this->set_state_(LinkState::WAIT_RESPONSE);
      } else if (byte == P300_NACK) {
        this->job_failed_("NACK");
      } else if (byte == P300_ENQ) {
        this->job_failed_("controller in KW mode");
      }
      break;
    case LinkState::WAIT_RESPONSE:
      switch (this->reader_.feed(byte)) {
        case P300Reader::DONE:
          this->handle_response_();
          break;
        case P300Reader::BAD_LENGTH:
          this->job_failed_("bad telegram length");
          break;
        case P300Reader::BAD_CHECKSUM:
          this->job_failed_("checksum mismatch");
          break;
        case P300Reader::MORE:
          break;
      }
      break;
    default:
      break;
  }
}

void Vitotronic::handle_response_() {
  this->write_byte(P300_ACK);

  const uint8_t type = this->reader_.type();
  const uint8_t func = this->reader_.func();
  const uint16_t address = this->reader_.address();
  const uint8_t n = this->reader_.data_length();
  const uint8_t *data = this->reader_.data();

  if (address != this->req_address_ || func != this->req_func_) {
    this->job_failed_("response does not match request");
    return;
  }

  this->set_state_(LinkState::IDLE);
  this->last_tx_done_ = millis();
  this->consecutive_errors_ = 0;
  this->set_connected_(true);
  Job job = this->job_;
  this->job_ = Job::NONE;

  if (!this->reader_.is_complete_response(this->req_length_)) {
    // The link is fine, the controller just refused this address/length.
    this->stat_errors_++;
    ESP_LOGW(TAG, "Controller rejected %s of 0x%04X len %u (type 0x%02X)", func == P300_FUNC_WRITE ? "write" : "read",
             address, this->req_length_, type);
    if (job == Job::WRITE_READ || job == Job::WRITE || job == Job::WRITE_VERIFY)
      this->finish_write_(false, job == Job::WRITE ? "refused by controller" : "controller rejected the read");
    else if (job == Job::RAW)
      this->finish_raw_item_(false, "rejected by controller");
    else if (job == Job::IDENTIFY)
      this->identified_ = true;  // don't retry forever; writes stay locked
    return;
  }

  this->stat_reads_++;
  ESP_LOGV(TAG, "Read 0x%04X: %s", address, to_hex(data, n).c_str());
  switch (job) {
    case Job::IDENTIFY:
      this->handle_identity_(data, n);
      break;
    case Job::DATAPOINT:
      if (this->job_dp_ != nullptr) {
        this->job_dp_->on_data(data, n);
        for (auto *f : this->job_dp_->followers_)
          f->on_data(data, n);
      }
      break;
    case Job::RAW:
      ESP_LOGD(TAG, "Raw read 0x%04X: %s", address, to_hex(data, n).c_str());
      this->finish_raw_item_(true, to_hex(data, n));
      break;
    case Job::WRITE_READ:
    case Job::WRITE:
    case Job::WRITE_VERIFY:
      this->handle_write_step_(job, data, n);
      break;
    default:
      break;
  }
}

void Vitotronic::deliver_block_(uint16_t address, const uint8_t *data, uint8_t n) {
  for (auto *dp : this->datapoints_) {
    if (dp->address_ == address && dp->length_ == n)
      dp->on_data(data, n);
  }
}

void Vitotronic::handle_identity_(const uint8_t *data, uint8_t len) {
  this->identified_ = true;
  this->device_id_ = encode_uint16(data[0], data[1]);
  this->identity_ok_ = this->expected_device_id_ != 0 && this->device_id_ == this->expected_device_id_;
  char info[64];
  snprintf(info, sizeof(info), "Device ID: %04X, HW: %02X, SW: %02X", this->device_id_, len > 2 ? data[2] : 0,
           len > 3 ? data[3] : 0);
  if (this->identity_ok_) {
    ESP_LOGI(TAG, "Controller identified: %s", info);
  } else {
    ESP_LOGE(TAG, "Controller %s does not match expected device id 0x%04X, writes are locked", info,
             this->expected_device_id_);
  }
#ifdef USE_TEXT_SENSOR
  if (this->device_info_text_sensor_ != nullptr)
    this->device_info_text_sensor_->publish_state(info);
#endif
}

void Vitotronic::job_failed_(const char *reason) {
  this->stat_errors_++;
  ESP_LOGW(TAG, "Request 0x%04X failed: %s", this->req_address_, reason);
  Job job = this->job_;
  this->job_ = Job::NONE;
  if (job == Job::RAW)
    this->finish_raw_item_(false, reason);
  if (job == Job::WRITE)
    this->finish_write_(false, std::string("no confirmation (") + reason + "), value may or may not be written");
  else if (job == Job::WRITE_READ || job == Job::WRITE_VERIFY)
    this->finish_write_(false, reason);
  this->last_tx_done_ = millis();
  if (++this->consecutive_errors_ >= ERRORS_BEFORE_RESET) {
    this->consecutive_errors_ = 0;
    this->start_reset_();
  } else {
    // A sync is cheap and answered with ACK in either mode; it realigns the telegram stream.
    this->start_sync_();
  }
}

Datapoint *Vitotronic::next_due_datapoint_(uint32_t now) {
  Datapoint *best = nullptr;
  uint32_t best_overdue = 0;
  for (auto *dp : this->datapoints_) {
    if (dp->leader_ != nullptr)
      continue;  // read through its leader
    if (!dp->read_once_)
      return dp;  // first round: read everything once, in declaration order
    uint32_t age = now - dp->last_read_;
    if (age < dp->interval_)
      continue;
    uint32_t overdue = age - dp->interval_;
    if (best == nullptr || overdue > best_overdue) {
      best = dp;
      best_overdue = overdue;
    }
  }
  return best;
}

void Vitotronic::start_next_job_() {
  if (!this->identified_) {
    this->job_ = Job::IDENTIFY;
    this->send_read_(IDENTITY_ADDRESS, IDENTITY_LENGTH);
    return;
  }
  if (this->write_active_) {
    this->job_ = this->write_stage_;
    if (this->write_stage_ == Job::WRITE) {
      // Count the attempt before it goes out: an unconfirmed write may still have landed.
      this->writes_today_++;
      bool found = false;
      for (auto &entry : this->last_write_at_) {
        if (entry.first == this->write_.owner->address_) {
          entry.second = millis();
          found = true;
        }
      }
      if (!found)
        this->last_write_at_.emplace_back(this->write_.owner->address_, millis());
      this->send_write_(this->write_.owner->address_, this->write_block_, this->write_.owner->length_);
    } else {
      this->send_read_(this->write_.owner->address_, this->write_.owner->length_);
    }
    return;
  }
  if (this->raw_state_ == RawState::PENDING) {
    const RawItem &item = this->raw_items_[this->raw_index_];
    this->job_ = Job::RAW;
    this->send_read_(item.address, item.length);
    return;
  }
  const uint32_t now = millis();
  Datapoint *dp = this->next_due_datapoint_(now);
  if (dp == nullptr)
    return;
  // Mark as read up front: a failing address waits its interval instead of hogging the bus.
  dp->last_read_ = now;
  dp->read_once_ = true;
  this->job_ = Job::DATAPOINT;
  this->job_dp_ = dp;
  this->send_read_(dp->address_, dp->length_);
}

void Vitotronic::send_read_(uint16_t address, uint8_t length) {
  uint8_t frame[P300_MAX_TELEGRAM];
  const size_t size = p300_build_request(P300_FUNC_READ, address, length, nullptr, frame);
  this->req_address_ = address;
  this->req_length_ = length;
  this->req_func_ = P300_FUNC_READ;
  this->write_array(frame, size);
  this->set_state_(LinkState::WAIT_ACK);
}

void Vitotronic::send_write_(uint16_t address, const uint8_t *data, uint8_t length) {
  uint8_t frame[P300_MAX_TELEGRAM];
  const size_t size = p300_build_request(P300_FUNC_WRITE, address, length, data, frame);
  this->req_address_ = address;
  this->req_length_ = length;
  this->req_func_ = P300_FUNC_WRITE;
  ESP_LOGW(TAG, "Writing 0x%04X: %s", address, to_hex(data, length).c_str());
  this->write_array(frame, size);
  this->set_state_(LinkState::WAIT_ACK);
}

void Vitotronic::set_writes_enabled(bool enabled) {
  if (enabled != this->writes_enabled_)
    ESP_LOGW(TAG, "Writes %s", enabled ? "ALLOWED" : "disabled");
  this->writes_enabled_ = enabled;
}

const char *Vitotronic::write_refusal_(Datapoint *owner) {
  // Checks in the order of docs/optolink.md; the first that fails refuses the write.
  const uint32_t now = millis();
  if (now - this->write_window_start_ > 24UL * 3600 * 1000) {
    this->write_window_start_ = now;
    this->writes_today_ = 0;
  }
  if (!this->identity_ok_)
    return "controller identity not confirmed";
  if (!this->writes_enabled_)
    return "writes are disabled (Writes allowed is off)";
  if (!this->connected_)
    return "not connected to controller";
  if (this->write_active_)
    return "another write is in progress";
  if (this->writes_today_ >= this->max_writes_per_day_)
    return "daily write budget used up";
  for (auto &entry : this->last_write_at_) {
    if (entry.first == owner->address_ && now - entry.second < this->min_write_interval_)
      return "written too recently, try again shortly";
  }
  return nullptr;
}

bool Vitotronic::request_write(Datapoint *owner, const FieldSpec &field, int64_t value, const std::string &label) {
  const char *refusal = nullptr;
  bool registered = std::find(this->datapoints_.begin(), this->datapoints_.end(), owner) != this->datapoints_.end();
  if (!registered || field.end() > owner->length_) {
    refusal = "not a declared writable field";
  } else if (!field.fits(value)) {
    refusal = "value does not fit the field";
  } else {
    refusal = this->write_refusal_(owner);
  }
  if (refusal != nullptr) {
    char msg[160];
    snprintf(msg, sizeof(msg), "%s @0x%04X = %lld: REFUSED, %s", label.c_str(), owner->address_, (long long) value,
             refusal);
    this->report_write_(msg, false);
    return false;
  }
  this->write_ = PendingWrite{owner, field, value, label, {}, {}};
  this->write_stage_ = Job::WRITE_READ;
  this->write_active_ = true;
  return true;
}

bool Vitotronic::request_block_write(Datapoint *owner, const uint8_t *data, uint8_t len, const std::string &label,
                                     uint8_t verify_len) {
  const char *refusal = nullptr;
  bool registered = std::find(this->datapoints_.begin(), this->datapoints_.end(), owner) != this->datapoints_.end();
  if (!registered || len != owner->length_ || len > P300_MAX_DATA) {
    refusal = "not a declared writable block";
  } else {
    refusal = this->write_refusal_(owner);
  }
  if (refusal != nullptr) {
    char addr[8];
    snprintf(addr, sizeof(addr), "%04X", owner->address_);
    this->report_write_(label + " @0x" + addr + " = " + to_hex(data, len) + ": REFUSED, " + refusal, false);
    return false;
  }
  this->write_ = PendingWrite{owner, FieldSpec{}, 0, label, {}, {}};
  this->write_.whole_block = true;
  this->write_.verify_len = verify_len == 0 || verify_len > len ? len : verify_len;
  memcpy(this->write_.block, data, len);
  this->write_stage_ = Job::WRITE_READ;
  this->write_active_ = true;
  return true;
}

void Vitotronic::handle_write_step_(Job job, const uint8_t *data, uint8_t n) {
  const FieldSpec &field = this->write_.field;
  switch (job) {
    case Job::WRITE_READ: {
      // Read-modify-write: only the entity's own field changes, neighbouring bits stay intact.
      if (this->write_.whole_block) {
        memcpy(this->write_block_, this->write_.block, n);
      } else {
        memcpy(this->write_block_, data, n);
        field.encode(this->write_block_, this->write_.value);
      }
      this->write_.old_hex = to_hex(data, n);
      this->write_.new_hex = to_hex(this->write_block_, n);
      if (memcmp(this->write_block_, data, n) == 0) {
        this->deliver_block_(this->write_.owner->address_, data, n);
        this->finish_write_(true, "already set, nothing written");
        return;
      }
      this->write_stage_ = Job::WRITE;
      break;
    }
    case Job::WRITE:
      this->write_stage_ = Job::WRITE_VERIFY;
      break;
    case Job::WRITE_VERIFY:
      this->deliver_block_(this->write_.owner->address_, data, n);
      if (this->write_.whole_block ? memcmp(data, this->write_block_, this->write_.verify_len) == 0
                                   : field.decode(data) == this->write_.value) {
        this->finish_write_(true, "written and verified");
      } else {
        this->finish_write_(false, "read-back does not match (" + to_hex(data, n) + ")");
      }
      break;
    default:
      break;
  }
}

void Vitotronic::finish_write_(bool ok, const std::string &result) {
  if (!this->write_active_)
    return;
  this->write_active_ = false;
  this->write_stage_ = Job::NONE;
  char addr[8];
  snprintf(addr, sizeof(addr), "%04X", this->write_.owner->address_);
  std::string msg = this->write_.label + " @0x" + addr + ": ";
  if (!this->write_.old_hex.empty())
    msg += this->write_.old_hex + " -> " + this->write_.new_hex + ": ";
  msg += (ok ? "OK, " : "FAILED, ") + result;
  this->report_write_(msg, ok);
  this->write_.owner->on_write_done(ok);
}

void Vitotronic::report_write_(const std::string &message, bool ok) {
  this->last_write_message_ = message;
  this->last_write_ok_ = ok;
  if (ok) {
    ESP_LOGW(TAG, "Write %s", message.c_str());
  } else {
    ESP_LOGE(TAG, "Write %s", message.c_str());
  }
#ifdef USE_TEXT_SENSOR
  if (this->last_write_text_sensor_ != nullptr)
    this->last_write_text_sensor_->publish_state(message.substr(0, 255));
#endif
  for (auto &cb : this->write_callbacks_)
    cb(message, ok);
}

void Vitotronic::start_raw_(uint32_t key, std::vector<RawItem> &&items, const char *invalid) {
  if (this->raw_state_ == RawState::PENDING) {
    // Leave the running request alone. The caller sees that its key is not the current one; an
    // identical request (same key) simply shares the running one's result.
    if (key != this->raw_key_)
      ESP_LOGW(TAG, "Raw read refused: another raw read is in progress");
    return;
  }
  this->raw_key_ = key;
  this->raw_items_ = std::move(items);
  this->raw_index_ = 0;
  if (invalid != nullptr) {
    this->fail_raw_request_(invalid);
    return;
  }
  if (this->raw_items_.empty()) {
    this->fail_raw_request_("nothing to read");
    return;
  }
  for (auto &item : this->raw_items_) {
    if (item.length == 0 || item.length > P300_MAX_DATA) {
      this->fail_raw_request_("length must be 1..32");
      return;
    }
  }
  if (!this->connected_) {
    this->fail_raw_request_("not connected to controller");
    return;
  }
  this->raw_error_.clear();
  this->raw_ok_ = false;
  this->raw_state_ = RawState::PENDING;
}

void Vitotronic::fail_raw_request_(const std::string &error) {
  ESP_LOGW(TAG, "Raw read failed: %s", error.c_str());
  this->raw_ok_ = false;
  this->raw_error_ = error;
  this->raw_state_ = RawState::DONE;
}

void Vitotronic::finish_raw_item_(bool ok, std::string result) {
  if (this->raw_state_ != RawState::PENDING || this->raw_index_ >= this->raw_items_.size())
    return;
  RawItem &item = this->raw_items_[this->raw_index_++];
  item.ok = ok;
  item.result = std::move(result);
  if (this->raw_index_ >= this->raw_items_.size()) {
    this->raw_ok_ = true;
    this->raw_state_ = RawState::DONE;
  }
}

}  // namespace esphome::vitotronic
