#pragma once

// Modbus RTU from a bus we only listen to. The polling loop sees bytes in batches, so the 3.5-character pauses that
// separate RTU frames are invisible. A frame's length comes from its structure instead (function code, byte count),
// and its CRC confirms it. Requests and replies of the same function differ in length, so both are tried.
// The structure matters: "the shortest run with CRC 0" alone cuts every frame whose CRC high byte is 0x00 a byte
// short, since after the CRC's low byte the running CRC equals its high byte (1 frame in 256; seen in
// practice). That scan is only the fallback for function codes we don't know.
// A start that is no frame (after boot, or a corrupted byte) is dropped a byte at a time.
// No ESPHome dependencies, so the host tests in tests/modbus_sniffer can include it.

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome::modbus_sniffer {

// CRC-16/MODBUS: polynomial 0x8005 bit-reversed (0xA001), init 0xFFFF. Over a frame with its CRC appended it gives 0.
inline uint16_t crc16_modbus_update(uint16_t crc, uint8_t byte) {
  crc ^= byte;
  for (int i = 0; i < 8; i++)
    crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  return crc;
}

// The longest RTU frame: address, function, 252 data bytes, CRC.
static constexpr size_t MAX_FRAME = 256;
// Address, function, CRC: nothing shorter carries a CRC we could check.
static constexpr size_t MIN_FRAME = 4;

class FrameSplitter {
 public:
  static constexpr size_t CAPACITY = 2 * MAX_FRAME;

  // Room for this many more bytes.
  size_t space() const { return CAPACITY - this->len_; }
  void feed(const uint8_t *data, size_t len) {
    if (len > this->space())
      len = this->space();
    std::memcpy(this->buf_ + this->len_, data, len);
    this->len_ += len;
  }

  // The next complete frame, or nullptr when none is complete yet. Valid until the next call. Bytes dropped on the
  // way are added to `dropped`.
  const uint8_t *next(size_t &frame_len, uint32_t &dropped) {
    this->consume_();
    while (this->len_ >= 2) {
      size_t lengths[2];
      const int n = this->lengths_(lengths);
      size_t found = n < 0 ? this->scan_() : 0;
      bool waiting = n < 0 && found == 0 && this->len_ <= MAX_FRAME;
      for (int i = 0; i < n && found == 0; i++) {
        const size_t len = lengths[i];
        if (len == 0 || len > this->len_) {
          waiting |= len <= MAX_FRAME;  // 0: the byte count is still to come
        } else if (crc_ok_(len)) {
          found = len;
        }
      }
      if (found > 0) {
        this->taken_ = frame_len = found;
        return this->buf_;
      }
      if (waiting)
        return nullptr;
      this->drop_(1);
      dropped++;
    }
    return nullptr;
  }

 protected:
  // Removes the frame handed out by the previous next().
  void consume_() {
    if (this->taken_ > 0)
      this->drop_(this->taken_);
    this->taken_ = 0;
  }
  // The lengths a frame with this function code can have: request and reply. 0: not known yet (its byte count is
  // still to come). Returns how many, or -1 for a function code we don't know.
  int lengths_(size_t out[2]) const {
    const uint8_t function = this->buf_[1];
    if (function & 0x80) {  // exception reply: address, function, code, CRC
      out[0] = 5;
      return 1;
    }
    switch (function) {
      case 0x01:  // reads: request 8, reply 5 + byte count
      case 0x02:
      case 0x03:
      case 0x04:
        out[0] = 8;
        out[1] = this->len_ > 2 ? 5u + this->buf_[2] : 0;
        return 2;
      case 0x05:  // single writes: request and echo 8
      case 0x06:
        out[0] = 8;
        return 1;
      case 0x0F:  // multiple writes: reply 8, request 9 + byte count
      case 0x10:
        out[0] = 8;
        out[1] = this->len_ > 6 ? 9u + this->buf_[6] : 0;
        return 2;
      default:
        return -1;
    }
  }
  bool crc_ok_(size_t len) const {
    uint16_t crc = 0xFFFF;
    for (size_t k = 0; k < len; k++)
      crc = crc16_modbus_update(crc, this->buf_[k]);
    return crc == 0;
  }
  // Unknown function code: the shortest run with CRC 0, or 0.
  size_t scan_() const {
    uint16_t crc = 0xFFFF;
    for (size_t k = 0; k < this->len_; k++) {
      crc = crc16_modbus_update(crc, this->buf_[k]);
      if (k + 1 >= MIN_FRAME && crc == 0)
        return k + 1;
    }
    return 0;
  }
  void drop_(size_t n) {
    std::memmove(this->buf_, this->buf_ + n, this->len_ - n);
    this->len_ -= n;
  }

  uint8_t buf_[CAPACITY];
  size_t len_{0};
  size_t taken_{0};
};

// Pairs a client's read (function 3, 8 bytes: start and count) with the server's reply (byte count = 2 × count)
// and hands out the registers. Feed every frame to and from one server address. A reply only counts if it follows
// its read directly and in time, so a lost frame can't pair a reply with an older read.
class ReadTracker {
 public:
  static constexpr uint8_t READ_HOLDING_REGISTERS = 0x03;
  // The outdoor unit answers within ~10 ms; this leaves room for a late poll of the uart.
  static constexpr uint32_t REPLY_WINDOW_MS = 250;

  // Calls `on_register(register, value)` for each register of a reply that matches the read before it.
  // Returns true for such a reply.
  template<typename F> bool feed(const uint8_t *frame, size_t len, uint32_t now_ms, F &&on_register) {
    const uint16_t count = this->count_;
    this->count_ = 0;  // whatever this frame is, the pending read is answered or lost
    if (len < 5 || frame[1] != READ_HOLDING_REGISTERS)
      return false;
    if (len == 8) {
      this->start_ = (frame[2] << 8) | frame[3];
      this->count_ = (frame[4] << 8) | frame[5];
      this->read_ms_ = now_ms;
      return false;
    }
    if (count == 0 || frame[2] != 2 * count || len != 5u + frame[2] || now_ms - this->read_ms_ > REPLY_WINDOW_MS)
      return false;
    for (uint16_t i = 0; i < count; i++)
      on_register(static_cast<uint16_t>(this->start_ + i),
                  static_cast<uint16_t>((frame[3 + 2 * i] << 8) | frame[4 + 2 * i]));
    return true;
  }

 protected:
  uint16_t start_{0};
  uint16_t count_{0};
  uint32_t read_ms_{0};
};

}  // namespace esphome::modbus_sniffer
