#pragma once

// Viessmann KM-BUS slave on a TSS721 transceiver (MikroE M-Bus Slave Click). Reads every frame on the bus and, with
// `transmit` and a `vitotrol` role, answers the master as a Vitotrol 200-A with the room temperature from HA.
// Details: docs/km-bus.md.
//
// The master wants its answer within a few ms, so the bus is served by a FreeRTOS task of its own that blocks on the
// UART driver and answers from frames the role keeps ready; WiFi or API hiccups in loop() can't delay it. loop() only
// hands the task new values, decides whether we may answer at all (fail-safe), and logs and publishes what the task
// reports through a queue.

#include <atomic>
#include <string>

#include "codec.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "ea1.h"
#include "vitotrol.h"

#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif

#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

namespace esphome::kmbus {

class KMBus : public Component, public uart::UARTDevice {
  SUB_SENSOR(frames_per_minute)
  SUB_SENSOR(replies_per_minute)
  SUB_SENSOR(crc_errors)
  SUB_SENSOR(echo_errors)
  SUB_SENSOR(unparsed_bytes)
  SUB_SENSOR(room_temperature_sent)
#ifdef USE_BINARY_SENSOR
  SUB_BINARY_SENSOR(answering)
#endif
#ifdef USE_TEXT_SENSOR
  SUB_TEXT_SENSOR(status)
  SUB_TEXT_SENSOR(last_poll)
#endif

 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  void on_shutdown() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_label(const char *label) { this->label_ = label; }
  void set_transmit(bool transmit) { this->transmit_ = transmit; }
  void set_reply_delay(uint32_t ms) { this->reply_delay_ms_ = ms; }
  void set_echo(bool echo) { this->echo_enabled_ = echo; }
  void set_room_temperature_sensor(sensor::Sensor *s) { this->room_sensor_ = s; }
  void set_desired_temperature_sensor(sensor::Sensor *s) { this->desired_sensor_ = s; }
  void set_timeout(uint32_t ms) { this->timeout_ms_ = ms; }
  void set_vitotrol_identity(uint8_t slot, uint8_t type_id, uint8_t sn1, uint8_t sn2, uint8_t register_00) {
    this->vitotrol_.set_identity(slot, type_id, sn1, sn2, register_00);
  }
  // The "respond" switch: off keeps us silent whatever HA sends.
  void set_respond(bool respond) { this->respond_ = respond; }
  // The EA1 role (ea1.h): configured, and answering only while its own switch is on (off after every boot).
  void set_ea1_slot(uint8_t slot) {
    this->ea1_configured_ = true;
    this->ea1_.set_slot(slot);
  }
  void set_ea1_respond(bool respond);
  // Registers from `address` on; the ID search sets F9–FF this way without a flash.
  template<typename T> void ea1_set_registers(int32_t address, const T &values) {
    {
      LockGuard lock(this->mutex_);
      for (size_t i = 0; i < values.size(); i++)
        this->ea1_.set_register(static_cast<uint8_t>(address + i), static_cast<uint8_t>(values[i]));
    }
    this->log_ea1_registers_();
  }

 protected:
  // What the bus task reports to loop(), for the log and the entities.
  struct Event {
    enum Kind : uint8_t { FRAME, CRC_ERROR, ECHO_MISMATCH, ECHO_MISSING, UNPARSED };
    Kind kind;
    Vitotrol::Reply reply;
    uint8_t rx_len;
    uint8_t tx_len;
    uint8_t rx[MAX_FRAME];
    uint8_t tx[MAX_FRAME];
  };

  static void task_entry_(void *arg);
  void run_task_();
  void on_byte_(uint8_t byte, uint32_t now);
  void on_frame_(uint32_t now);
  void check_echo_(uint32_t now);
  void post_(const Event &event);

  void update_vitotrol_(uint32_t now);
  void log_ea1_registers_();
  void log_event_(const Event &event);
  void publish_();
  void publish_rates_();
  const char *status_() const;

  const char *label_{""};
  bool transmit_{false};
  uint32_t reply_delay_ms_{10};  // set once from the YAML, before the task starts
  bool echo_enabled_{true};
  sensor::Sensor *room_sensor_{nullptr};
  sensor::Sensor *desired_sensor_{nullptr};
  uint32_t timeout_ms_{30 * 60 * 1000};
  bool respond_{true};

  // Bus task. Everything below up to the counters is the task's own, apart from vitotrol_ (under mutex_).
  uart_port_t port_{UART_NUM_MAX};
  TaskHandle_t task_{nullptr};
  // Set by on_shutdown(); the task leaves its loop and clears running_, before the uart driver is deleted.
  std::atomic<bool> stop_{false};
  std::atomic<bool> running_{false};
  QueueHandle_t events_{nullptr};
  FrameReader reader_;
  Frame echo_;
  size_t echo_pos_{0};
  uint32_t echo_sent_ms_{0};

  Mutex mutex_;
  Vitotrol vitotrol_;
  std::atomic<bool> active_{false};  // set by loop(): the task may answer
  Ea1 ea1_;                          // under mutex_
  bool ea1_configured_{false};
  std::atomic<bool> ea1_active_{false};  // set by its switch (and transmit): the task may answer as EA1

  std::atomic<uint32_t> frames_{0};
  std::atomic<uint32_t> replies_{0};
  std::atomic<uint32_t> crc_errors_{0};
  std::atomic<uint32_t> echo_errors_{0};
  std::atomic<uint32_t> unparsed_bytes_{0};
  std::atomic<uint32_t> events_lost_{0};
  std::atomic<uint32_t> last_reply_ms_{0};

  // loop() side.
  bool have_fresh_{false};
  uint32_t last_fresh_ms_{0};
  float room_in_{NAN};
  float desired_in_{NAN};
  bool range_warned_{false};
  uint32_t frames_prev_{0};
  uint32_t replies_prev_{0};
  std::string last_poll_;
  bool last_poll_dirty_{false};
  bool answered_since_active_{false};
};

}  // namespace esphome::kmbus
