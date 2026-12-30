#pragma once

// Viessmann Vitotronic over the Optolink (protocol P300, see p300.h) for ESPHome. The hub owns the
// link and a scheduler that reads every datapoint at its own interval; entities sharing an address
// and length share one read. Writes all go through request_write()/request_block_write(), which
// enforce the guards from docs/optolink.md ("Write protection").

#include <functional>
#include <string>
#include <vector>

#include "codec.h"
#include "p300.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"

#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif

namespace esphome::vitotronic {

static constexpr size_t MAX_RAW_BATCH = 256;

class Vitotronic;

// A controller value that is read periodically by the hub's scheduler.
class Datapoint {
 public:
  void set_address(uint16_t address) { this->address_ = address; }
  void set_length(uint8_t length) { this->length_ = length; }
  // From the entity's update_interval (cg.register_component emits it).
  void set_update_interval(uint32_t interval_ms) { this->interval_ = interval_ms; }
  uint16_t get_address() const { return this->address_; }
  uint8_t get_length() const { return this->length_; }

  // `data` is the whole block that was read (length_ bytes).
  virtual void on_data(const uint8_t *data, uint8_t len) = 0;
  // Called when the link is lost, so entities stop showing stale values.
  virtual void on_unavailable() {}
  // Result of a write this entity requested. On success the verified block has already been
  // delivered through on_data(); on failure the entity should show its real state again.
  virtual void on_write_done(bool ok) {}

 protected:
  friend class Vitotronic;
  // For the entities' dump_config().
  void log_datapoint_(const char *tag) const;

  uint16_t address_{0};
  uint8_t length_{1};
  uint32_t interval_{60000};
  uint32_t last_read_{0};
  bool read_once_{false};
  // Entities reading the same address and length share one bus read: the first one registered
  // is scheduled and the others are fed from its response.
  Datapoint *leader_{nullptr};
  std::vector<Datapoint *> followers_;
};

class Vitotronic final : public Component, public uart::UARTDevice {
#ifdef USE_BINARY_SENSOR
  SUB_BINARY_SENSOR(connected)
#endif
#ifdef USE_TEXT_SENSOR
  SUB_TEXT_SENSOR(device_info)
  // Audit trail: one line per write attempt, including refused ones.
  SUB_TEXT_SENSOR(last_write)
#endif

 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void register_datapoint(Datapoint *dp) { this->datapoints_.push_back(dp); }
  void set_expected_device_id(uint16_t id) { this->expected_device_id_ = id; }

  // Write guards (see docs/optolink.md, "Write protection").
  void set_writes_enabled(bool enabled);
  bool are_writes_enabled() const { return this->writes_enabled_; }
  void set_min_write_interval(uint32_t ms) { this->min_write_interval_ = ms; }
  void set_max_writes_per_day(uint16_t n) { this->max_writes_per_day_ = n; }
  void add_on_write_callback(std::function<void(const std::string &, bool)> &&cb) {
    this->write_callbacks_.push_back(std::move(cb));
  }
  // The only way to change anything on the controller. Only writable entities call this, with
  // their own compile-time address and field; the value has already passed the entity's bounds.
  // Returns false (and reports why) when the write is refused before touching the bus.
  bool request_write(Datapoint *owner, const FieldSpec &field, int64_t value, const std::string &label);
  // Same guards, but replaces the owner's whole block (time programmes, clock). `data` must be
  // exactly the owner's length. The read-back must match the first `verify_len` bytes (all of
  // them by default; the clock skips its seconds, which move on between write and read-back).
  bool request_block_write(Datapoint *owner, const uint8_t *data, uint8_t len, const std::string &label,
                           uint8_t verify_len = 0);
  // Reads this datapoint as soon as the bus is free, outside its normal interval.
  void request_read(Datapoint *dp) { (dp->leader_ != nullptr ? dp->leader_ : dp)->read_once_ = false; }
  bool write_in_progress() const { return this->write_active_; }
  // Outcome of the most recent write attempt, as reported to on_write.
  const std::string &last_write_message() const { return this->last_write_message_; }
  bool last_write_ok() const { return this->last_write_ok_; }

  bool is_connected() const { return this->connected_; }
  // True once the controller identified itself with the expected device id.
  bool is_identity_ok() const { return this->identity_ok_; }
  uint16_t get_device_id() const { return this->device_id_; }

  // Ad-hoc reads for exploring addresses from HA (see the read_raw API actions). One request runs
  // at a time. A request is identified by a key of its own arguments (raw_key() or raw_batch_key()), which the caller
  // passes to the result getters: a request made while another is running is refused without
  // touching it, and a caller whose request is not the current one gets an error instead of
  // somebody else's data.
  struct RawItem {
    uint16_t address;
    uint8_t length;
    bool ok;
    std::string result;  // hex bytes when ok, otherwise the error
  };
  static uint32_t raw_key(int32_t address, int32_t length) {
    return raw_key_add_(raw_key_add_(RAW_KEY_SEED, address), length);
  }
  template<typename T> static uint32_t raw_batch_key(const T &addresses, const T &lengths) {
    uint32_t key = raw_key_add_(raw_key_add_(RAW_KEY_SEED, addresses.size()), lengths.size());
    for (size_t i = 0; i < addresses.size(); i++)
      key = raw_key_add_(key, addresses[i]);
    for (size_t i = 0; i < lengths.size(); i++)
      key = raw_key_add_(key, lengths[i]);
    return key;
  }
  void request_raw_read(int32_t address, int32_t length) {
    this->start_raw_(raw_key(address, length), {RawItem{(uint16_t) address, (uint8_t) length, false, {}}},
                     raw_item_invalid_(address, length));
  }
  template<typename T> void request_raw_batch(const T &addresses, const T &lengths) {
    std::vector<RawItem> items;
    const char *invalid = nullptr;
    if (addresses.size() != lengths.size() || addresses.size() > MAX_RAW_BATCH) {
      invalid = "addresses and lengths must have the same size, at most 256";
    } else {
      for (size_t i = 0; i < addresses.size() && invalid == nullptr; i++) {
        invalid = raw_item_invalid_(addresses[i], lengths[i]);
        items.push_back(RawItem{(uint16_t) addresses[i], (uint8_t) lengths[i], false, {}});
      }
    }
    this->start_raw_(raw_batch_key(addresses, lengths), std::move(items), invalid);
  }
  // The request with this key has finished, or is not the current one (then raw_error() says so).
  bool raw_done(uint32_t key) const { return key != this->raw_key_ || this->raw_state_ == RawState::DONE; }
  // Overall result: the request was accepted and every item was attempted.
  bool raw_ok(uint32_t key) const {
    return key == this->raw_key_ && this->raw_state_ == RawState::DONE && this->raw_ok_;
  }
  std::string raw_error(uint32_t key) const {
    return key != this->raw_key_ ? std::string("another raw read is in progress, try again") : this->raw_error_;
  }
  // Only meaningful when raw_ok(key).
  const std::vector<RawItem> &raw_items() const { return this->raw_items_; }

 protected:
  enum class LinkState : uint8_t { RESET, WAIT_ENQ, WAIT_SYNC_ACK, IDLE, WAIT_ACK, WAIT_RESPONSE };
  enum class RawState : uint8_t { NONE, PENDING, DONE };
  enum class Job : uint8_t { NONE, IDENTIFY, DATAPOINT, RAW, WRITE_READ, WRITE, WRITE_VERIFY };

  struct PendingWrite {
    Datapoint *owner;
    FieldSpec field;
    int64_t value;
    std::string label;
    std::string old_hex;
    std::string new_hex;
    bool whole_block{false};
    uint8_t verify_len{0};
    uint8_t block[P300_MAX_DATA]{};
  };

  void set_state_(LinkState state);
  void start_reset_();
  void start_listen_();
  void start_sync_();
  void start_next_job_();
  void send_read_(uint16_t address, uint8_t length);
  void send_write_(uint16_t address, const uint8_t *data, uint8_t length);
  // Checks every write guard; returns the reason for refusal, or nullptr.
  const char *write_refusal_(Datapoint *owner);
  void handle_write_step_(Job job, const uint8_t *data, uint8_t n);
  void finish_write_(bool ok, const std::string &result);
  void report_write_(const std::string &message, bool ok);
  void deliver_block_(uint16_t address, const uint8_t *data, uint8_t n);
  void handle_byte_(uint8_t byte);
  void handle_response_();
  void job_failed_(const char *reason);
  // `invalid`: the request's arguments are wrong (reported to this caller only).
  void start_raw_(uint32_t key, std::vector<RawItem> &&items, const char *invalid);
  void fail_raw_request_(const std::string &error);
  void finish_raw_item_(bool ok, std::string result);
  static const char *raw_item_invalid_(int32_t address, int32_t length) {
    if (address < 0 || address > 0xFFFF)
      return "address must be 0x0000..0xFFFF";
    if (length < 1 || length > P300_MAX_DATA)
      return "length must be 1..32";
    return nullptr;
  }
  static constexpr uint32_t RAW_KEY_SEED = 2166136261UL;  // FNV-1a
  static uint32_t raw_key_add_(uint32_t key, uint32_t value) {
    for (int i = 0; i < 4; i++)
      key = (key ^ ((value >> (8 * i)) & 0xFF)) * 16777619UL;
    return key;
  }
  void group_datapoints_();
  void set_connected_(bool connected);
  void handle_identity_(const uint8_t *data, uint8_t len);
  Datapoint *next_due_datapoint_(uint32_t now);

  // Filled from codegen before setup(), read-only afterwards.
  std::vector<Datapoint *> datapoints_;

  LinkState state_{LinkState::RESET};
  uint32_t state_since_{0};
  uint32_t last_tx_done_{0};
  P300Reader reader_;

  // Current transaction
  Job job_{Job::NONE};
  Datapoint *job_dp_{nullptr};
  uint16_t req_address_{0};
  uint8_t req_length_{0};
  uint8_t req_func_{P300_FUNC_READ};

  uint8_t consecutive_errors_{0};
  uint32_t last_enq_{0};
  uint32_t probe_after_{0};
  bool enq_seen_{false};
  bool connected_{false};
  bool was_connected_{false};

  uint16_t expected_device_id_{0};
  uint16_t device_id_{0};
  bool identity_ok_{false};
  bool identified_{false};

  RawState raw_state_{RawState::NONE};
  uint32_t raw_key_{0};  // key of the current (or last) request
  std::vector<RawItem> raw_items_;
  size_t raw_index_{0};
  bool raw_ok_{false};
  std::string raw_error_;

  bool writes_enabled_{false};
  uint32_t min_write_interval_{15000};
  uint16_t max_writes_per_day_{50};
  uint16_t writes_today_{0};
  uint32_t write_window_start_{0};
  std::vector<std::pair<uint16_t, uint32_t>> last_write_at_;
  bool write_active_{false};
  Job write_stage_{Job::NONE};  // next write step to put on the bus
  PendingWrite write_;
  uint8_t write_block_[P300_MAX_DATA];
  std::vector<std::function<void(const std::string &, bool)>> write_callbacks_;
  std::string last_write_message_;
  bool last_write_ok_{false};

  uint32_t stat_reads_{0};
  uint32_t stat_errors_{0};
};

// Fires after every write attempt, including refused ones: message is a one-line audit record.
class WriteTrigger : public Trigger<std::string, bool> {
 public:
  explicit WriteTrigger(Vitotronic *parent) {
    parent->add_on_write_callback([this](const std::string &message, bool ok) { this->trigger(message, ok); });
  }
};

}  // namespace esphome::vitotronic
