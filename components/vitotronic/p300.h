#pragma once

// Viessmann Optolink, protocol P300 (VS2): telegram building and receiving. Pure C++ without
// ESPHome dependencies, so the host tests (tests/vitotronic/codec_test.cpp) can check it.
//
// 4800 baud 8E2, values little-endian.
// Link setup: send EOT (0x04) -> controller answers ENQ (0x05) -> send 16 00 00 -> ACK (0x06).
// Telegram: 41 LEN TYPE FUNC ADDR_H ADDR_L N [DATA] CHK, LEN counts TYPE..DATA,
// CHK = sum(LEN..DATA) & 0xFF. Controller ACKs a request, then sends its response telegram,
// which we ACK in turn.

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome::vitotronic {

static constexpr uint8_t P300_START = 0x41;
static constexpr uint8_t P300_ACK = 0x06;
static constexpr uint8_t P300_NACK = 0x15;
static constexpr uint8_t P300_ENQ = 0x05;
static constexpr uint8_t P300_EOT = 0x04;
static constexpr uint8_t P300_SYNC[] = {0x16, 0x00, 0x00};
static constexpr uint8_t P300_TYPE_REQUEST = 0x00;
static constexpr uint8_t P300_TYPE_RESPONSE = 0x01;
static constexpr uint8_t P300_TYPE_ERROR = 0x03;
static constexpr uint8_t P300_FUNC_READ = 0x01;
static constexpr uint8_t P300_FUNC_WRITE = 0x02;
// Largest block the controller hands out in one telegram.
static constexpr uint8_t P300_MAX_DATA = 32;
// Start byte, LEN, TYPE, FUNC, ADDR_H, ADDR_L, N, then data and CHK.
static constexpr uint8_t P300_MAX_TELEGRAM = 8 + P300_MAX_DATA;

// Sum of LEN..DATA; `size` is the telegram up to and excluding CHK.
inline uint8_t p300_checksum(const uint8_t *telegram, size_t size) {
  uint8_t sum = 0;
  for (size_t i = 1; i < size; i++)
    sum += telegram[i];
  return sum;
}

// Builds a request into `out` (P300_MAX_TELEGRAM bytes) and returns its size. A read passes
// data = nullptr; a write carries `length` data bytes.
inline size_t p300_build_request(uint8_t func, uint16_t address, uint8_t length, const uint8_t *data, uint8_t *out) {
  const uint8_t payload = data != nullptr ? length : 0;
  out[0] = P300_START;
  out[1] = 5 + payload;
  out[2] = P300_TYPE_REQUEST;
  out[3] = func;
  out[4] = address >> 8;
  out[5] = address & 0xFF;
  out[6] = length;
  if (payload > 0)
    memcpy(out + 7, data, payload);
  out[7 + payload] = p300_checksum(out, 7 + payload);
  return 8 + payload;
}

// Collects one response telegram, byte by byte.
class P300Reader {
 public:
  enum Result : uint8_t { MORE, DONE, BAD_LENGTH, BAD_CHECKSUM };

  void reset() { this->len_ = 0; }

  Result feed(uint8_t byte) {
    if (this->len_ == 0 && byte != P300_START)
      return MORE;  // skip noise before the start byte
    if (this->len_ >= P300_MAX_TELEGRAM)
      return BAD_LENGTH;  // fed on after a result without reset()
    this->buf_[this->len_++] = byte;
    if (this->len_ == 2 && (byte < 5 || byte > P300_MAX_DATA + 5))
      return BAD_LENGTH;
    if (this->len_ >= 2 && this->len_ == this->buf_[1] + 3)
      return p300_checksum(this->buf_, this->len_ - 1) == this->buf_[this->len_ - 1] ? DONE : BAD_CHECKSUM;
    return MORE;
  }

  // Valid after DONE.
  uint8_t type() const { return this->buf_[2]; }
  uint8_t func() const { return this->buf_[3]; }
  uint16_t address() const { return (uint16_t) (this->buf_[4] << 8 | this->buf_[5]); }
  uint8_t data_length() const { return this->buf_[6]; }
  const uint8_t *data() const { return &this->buf_[7]; }
  // True for a proper answer to a request of `length` bytes: a read response carries the data,
  // a write is acknowledged without any (41 05 01 02 AH AL N CHK). Anything else, including an
  // error telegram (type 0x03), means the controller refused the address or length.
  bool is_complete_response(uint8_t length) const {
    const uint8_t expected = this->func() == P300_FUNC_WRITE ? 5 : 5 + this->data_length();
    return this->type() == P300_TYPE_RESPONSE && this->data_length() == length && this->buf_[1] == expected;
  }

 protected:
  uint8_t buf_[P300_MAX_TELEGRAM];
  uint8_t len_{0};
};

}  // namespace esphome::vitotronic
