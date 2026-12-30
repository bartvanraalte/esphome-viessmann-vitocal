#pragma once

// The EA1 extension role on the KM-BUS (Erweiterung EA1, 7452091). No capture of a real EA1 was available; found
// by experiment on a WO1C (docs/km-bus.md):
//
// - With coding 7010 = 1 the WO1C polls class 0x04, slot 0x12 for 8 bytes from 0xF8, twice about every 10 s:
//   `04 00 33 0A 12 01 F8 08 50 0F`. It accepts the answer with F9 = 0x15 (set by the node at boot).
// - Then, every ~10 s: reads 0x20–0x22 (the inputs), a write `B3 [02 00][10 00]` (outputs?) and now and then a read of
//   0x00–0x01; also 16 registers from 0xE0 at start-up.
// - Inputs: 0x21 bit 1 = DE2, bit 2 = DE3, 0x22 = the 0–10 V input as a raw byte. With 7E80 = 1, DE2/DE3 are the Smart
//   Grid contacts 1/2.
// - The master does not wait for an answer to its writes: it talks to the next slave ~20 ms later, so a pong
//   collides. Writes are stored in the registers and not answered.
//
// Every register reads 0 until set (KMBus::ea1_set_registers). The role never sends anything on its own: a ping or a
// table request gets an empty pong, a read gets the registers, a write (registers or table) gets nothing.
// No ESPHome dependencies.

#include <cstdint>

#include "codec.h"
#include "vitotrol.h"

namespace esphome::kmbus {

class Ea1 {
 public:
  static constexpr uint8_t CLASS = 0x04;
  using Reply = Vitotrol::Reply;  // the same kinds of answer: ID, REGISTERS, PONG

  Ea1() { this->registers_[0xF8] = CLASS; }

  void set_slot(uint8_t slot) { this->slot_ = slot; }
  uint8_t slot() const { return this->slot_; }
  void set_register(uint8_t address, uint8_t value) { this->registers_[address] = value; }
  uint8_t get_register(uint8_t address) const { return this->registers_[address]; }

  // Fills `out` with the answer to a complete, CRC-checked master frame.
  Reply reply(const uint8_t *frame, size_t len, Frame &out) {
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
      case CMD_DATA_1:
      case CMD_DATA_N:
        for (size_t i = 0; i + 1 < data_len; i += 2)
          this->registers_[data[i]] = data[i + 1];
        return Reply::NONE;
      case CMD_TABLE:  // a write as well: no answer, like the Vitotrol
        return Reply::NONE;
      case CMD_PING:
      case CMD_TABLE_REQUEST:
        build_frame(out, CLASS_MASTER, CLASS, CMD_PONG, this->slot_, 0x01, nullptr, 0);
        return Reply::PONG;
      default:
        return Reply::NONE;
    }
  }

 protected:
  Reply read_(Frame &out, uint8_t cmd, uint8_t address, uint8_t count) const {
    static constexpr size_t MAX_COUNT = (MAX_FRAME - MIN_FRAME) / 2;
    if (count == 0 || count > MAX_COUNT)
      return Reply::NONE;
    uint8_t payload[2 * MAX_COUNT];
    for (uint8_t i = 0; i < count; i++) {
      const uint8_t a = static_cast<uint8_t>(address + i);
      payload[2 * i] = a;
      payload[2 * i + 1] = this->registers_[a];
    }
    build_frame(out, CLASS_MASTER, CLASS, cmd, this->slot_, 0x01, payload, 2 * count);
    return address == 0xF8 ? Reply::ID : Reply::REGISTERS;
  }

  uint8_t slot_{0x12};
  uint8_t registers_[256]{};
};

}  // namespace esphome::kmbus
