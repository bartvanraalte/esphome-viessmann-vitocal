#pragma once

// The Vitotrol 200-A role on the KM-BUS: which frame answers which master frame. Frame forms come from captures
// in WiFiVitotrol (built on a WO1C, github.com/dumpfheimer/WiFiVitotrol) and openv issue #387; the host tests in
// tests/kmbus replay those captures. No ESPHome dependencies.
//
// - ID poll, 0x33 for 4 bytes from 0xF8: B3 with [F8 class][F9 id][FA sn1][FB sn2]. The WO1C only accepts id
//   0x34 (Vitotrol 200-A), not 0x38 (Vitotrol 300).
// - Other 0x31/0x33 reads: B1/B3 with [address value] pairs. Register 0x00 is read right after the ID; what a real
//   Vitotrol holds there is unknown (0x01 in the script of openv #387 and WiFiVitotrol until 2025, 0x12 in WiFiVitotrol since,
//   0x00 before 2025-02; the master went on to pings with each), so it is configurable.
// - Ping: the slave's only chance to send something. Room temperature (table 0x20) when due, else the desired
//   temperature (table 0x15) when changed, else an empty pong.
// - Table request 0x3F (the 0x34-prefixed frames): pong.
// - The master writing to us (0xB1, 0xB3, table 0xBF, the commands with bit 7 set): no answer. The master doesn't
//   wait for one: with the EA1 on the bus it sends its next frame ~20 ms later, and our pong (~75 ms at 1200 baud)
//   collided with it about once a minute. WiFiVitotrol pongs these, but it only ran alone on the bus.
// - Broadcasts (DA 0xFF) and everything for other classes or slots: no answer. WiFiVitotrol pongs broadcasts as
//   well; nothing says a real Vitotrol does, and keeping quiet can't collide with another slave.
//
// Values outside 10–30 °C are never sent: setting one clears the value instead.

#include <cmath>
#include <cstdint>

#include "codec.h"

namespace esphome::kmbus {

class Vitotrol {
 public:
  static constexpr uint8_t CLASS = 0x11;
  static constexpr float MIN_TEMPERATURE = 10.0f;
  static constexpr float MAX_TEMPERATURE = 30.0f;
  // WiFiVitotrol sends the room temperature every 30 s.
  static constexpr uint32_t ROOM_PERIOD_MS = 30000;

  enum class Reply : uint8_t {
    NONE,   // not for us, or a command we don't know: stay quiet
    WRITE,  // the master writing to us: no answer expected
    ID,
    REGISTERS,
    PONG,
    ROOM_TEMPERATURE,
    DESIRED_TEMPERATURE,
  };

  void set_identity(uint8_t slot, uint8_t id, uint8_t sn1, uint8_t sn2, uint8_t register_00) {
    this->slot_ = slot;
    this->id_ = id;
    this->sn1_ = sn1;
    this->sn2_ = sn2;
    this->register_00_ = register_00;
  }
  uint8_t slot() const { return this->slot_; }

  // In 0.1 °C. NAN or out of range: nothing is sent.
  void set_room_temperature(float celsius) {
    const int tenths = in_range(celsius) ? static_cast<int>(std::lround(celsius * 10.0f)) : -1;
    if (tenths == this->room_tenths_)
      return;
    this->room_tenths_ = tenths;
    if (tenths < 0) {
      this->room_frame_.len = 0;
      return;
    }
    // 16 bit little endian (WiFiVitotrol splits it at 25.5 °C into low byte and a high byte of 1), then 00.
    const uint8_t payload[] = {0x20, static_cast<uint8_t>((tenths & 0xFF) ^ DATA_XOR),
                               static_cast<uint8_t>((tenths >> 8) ^ DATA_XOR), 0x00 ^ DATA_XOR};
    this->build_(this->room_frame_, CMD_TABLE, payload, sizeof(payload));
    this->room_due_ = true;
  }

  // In whole °C, rounded down (the table has no fractions; a thermostat at 21.5 asks for 21, never more than it
  // says). NAN or out of range: nothing is sent. Sent once per change.
  void set_desired_temperature(float celsius) {
    const int degrees = in_range(celsius) ? static_cast<int>(std::floor(celsius)) : -1;
    if (degrees == this->desired_degrees_)
      return;
    this->desired_degrees_ = degrees;
    if (degrees < 0) {
      this->desired_frame_.len = 0;
      this->desired_due_ = false;
      return;
    }
    // [0C][heating circuit 1][CD = normal room temperature, CE = reduced][T][00]. WiFiVitotrol's form; the
    // capture in openv #387 (`15 A6 AB 67 BC AA AA 92 AA`) starts the same, the bytes after T seem to be ignored.
    const uint8_t payload[] = {
        0x15,           0x0C ^ DATA_XOR, 0x01 ^ DATA_XOR, 0xCD ^ DATA_XOR, static_cast<uint8_t>(degrees ^ DATA_XOR),
        0x00 ^ DATA_XOR};
    this->build_(this->desired_frame_, CMD_TABLE, payload, sizeof(payload));
    this->desired_due_ = true;
  }

  // The room temperature being sent, NAN if none.
  float room_temperature() const { return this->room_tenths_ < 0 ? NAN : this->room_tenths_ / 10.0f; }

  // Fills `out` with the answer to a complete, CRC-checked master frame.
  Reply reply(const uint8_t *frame, size_t len, uint32_t now_ms, Frame &out) {
    out.len = 0;
    if (len < MIN_FRAME || frame[POS_SA] != CLASS_MASTER || frame[POS_DA] != CLASS || frame[POS_DSL] != this->slot_)
      return Reply::NONE;
    const uint8_t *data = frame + HEADER;
    const size_t data_len = len - MIN_FRAME;
    switch (frame[POS_CMD]) {
      case CMD_READ_1:
        if (data_len < 1)
          return Reply::NONE;
        return this->read_(out, CMD_DATA_1, data[0], 1);
      case CMD_READ_N:
        if (data_len < 2)
          return Reply::NONE;
        return this->read_(out, CMD_DATA_N, data[0], data[1]);
      case CMD_PING:
        if (this->room_frame_.len > 0 && (this->room_due_ || now_ms - this->room_sent_ms_ >= ROOM_PERIOD_MS)) {
          out = this->room_frame_;
          this->room_due_ = false;
          this->room_sent_ms_ = now_ms;
          return Reply::ROOM_TEMPERATURE;
        }
        if (this->desired_due_) {
          out = this->desired_frame_;
          this->desired_due_ = false;
          return Reply::DESIRED_TEMPERATURE;
        }
        this->build_(out, CMD_PONG, nullptr, 0);
        return Reply::PONG;
      case CMD_DATA_1:
      case CMD_DATA_N:
      case CMD_TABLE:
        return Reply::WRITE;
      case CMD_TABLE_REQUEST:
        this->build_(out, CMD_PONG, nullptr, 0);
        return Reply::PONG;
      default:
        return Reply::NONE;
    }
  }

  // Forget what has been sent, so the next pings send both values again (after we were silent for a while).
  void resend() {
    this->room_due_ = this->room_frame_.len > 0;
    this->desired_due_ = this->desired_frame_.len > 0;
  }

  static bool in_range(float celsius) {
    return !std::isnan(celsius) && celsius >= MIN_TEMPERATURE && celsius <= MAX_TEMPERATURE;
  }

 protected:
  void build_(Frame &out, uint8_t cmd, const uint8_t *payload, size_t len) const {
    build_frame(out, CLASS_MASTER, CLASS, cmd, this->slot_, 0x01, payload, len);
  }

  uint8_t register_(uint8_t address) const {
    switch (address) {
      case 0x00:
        return this->register_00_;
      case 0xF8:
        return CLASS;
      case 0xF9:
        return this->id_;
      case 0xFA:
        return this->sn1_;
      case 0xFB:
        return this->sn2_;
      default:
        return 0x00;
    }
  }

  Reply read_(Frame &out, uint8_t cmd, uint8_t address, uint8_t count) const {
    static constexpr size_t MAX_COUNT = (MAX_FRAME - MIN_FRAME) / 2;
    if (count == 0 || count > MAX_COUNT)
      return Reply::NONE;
    uint8_t payload[2 * MAX_COUNT];
    for (uint8_t i = 0; i < count; i++) {
      const uint8_t a = static_cast<uint8_t>(address + i);
      payload[2 * i] = a;
      payload[2 * i + 1] = this->register_(a);
    }
    this->build_(out, cmd, payload, 2 * count);
    return address == 0xF8 ? Reply::ID : Reply::REGISTERS;
  }

  uint8_t slot_{0x01};
  uint8_t id_{0x34};
  uint8_t sn1_{0x00};
  uint8_t sn2_{0x05};
  uint8_t register_00_{0x12};

  int room_tenths_{-1};
  Frame room_frame_;
  bool room_due_{false};
  uint32_t room_sent_ms_{0};

  int desired_degrees_{-1};
  Frame desired_frame_;
  bool desired_due_{false};
};

}  // namespace esphome::kmbus
