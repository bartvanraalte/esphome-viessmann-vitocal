#pragma once

// KM-BUS (Viessmann) framing: [DA][SA][CMD][LEN][DSL][SSK][data…][CRC lo][CRC hi]. LEN counts the whole frame,
// CRC included, and the CRC is CRC-16/KERMIT over everything before it, low byte first. A capture from a WO1C
// confirms both: the master's ID poll `11 00 33 0A 01 01 F8 04 49 EF` is 10 bytes. Field names follow openv and
// WiFiVitotrol (DSL = the slave's internal slot, SSK = source subclass, always 01).
// No ESPHome dependencies, so the host tests in tests/kmbus can include it.

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome::kmbus {

// CRC-16/KERMIT: polynomial 0x1021 bit-reversed (0x8408), init 0, no final XOR. "123456789" gives 0x2189.
inline uint16_t crc16_kermit_update(uint16_t crc, uint8_t byte) {
  crc ^= byte;
  for (int i = 0; i < 8; i++)
    crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
  return crc;
}

inline uint16_t crc16_kermit(const uint8_t *data, size_t len) {
  uint16_t crc = 0;
  for (size_t i = 0; i < len; i++)
    crc = crc16_kermit_update(crc, data[i]);
  return crc;
}

// Byte positions in a frame.
static constexpr size_t POS_DA = 0;  // destination class (0x00 master, 0x11 Vitotrol, 0xFF broadcast)
static constexpr size_t POS_SA = 1;  // source class
static constexpr size_t POS_CMD = 2;
static constexpr size_t POS_LEN = 3;  // length of the whole frame
static constexpr size_t POS_DSL = 4;  // slot of the slave the frame is to or from
static constexpr size_t POS_SSK = 5;
static constexpr size_t HEADER = 6;

// A frame without data: header plus CRC.
static constexpr size_t MIN_FRAME = HEADER + 2;
// The longest frame seen anywhere is 40 bytes (a master reply to a table 0x15 query, openv #387).
static constexpr size_t MAX_FRAME = 48;

static constexpr uint8_t CLASS_MASTER = 0x00;
static constexpr uint8_t CLASS_BROADCAST = 0xFF;
// Data of the table commands (0xBF, 0x3F) is sent XOR 0xAA, the first byte (the table number) excepted.
static constexpr uint8_t DATA_XOR = 0xAA;

// Commands. The same code is used in both directions: 0xB1/0xB3 is the master writing to the slave as well as the
// slave answering a 0x31/0x33 read.
static constexpr uint8_t CMD_PING = 0x00;
static constexpr uint8_t CMD_READ_1 = 0x31;
static constexpr uint8_t CMD_READ_N = 0x33;
static constexpr uint8_t CMD_TABLE_REQUEST = 0x3F;
static constexpr uint8_t CMD_PONG = 0x80;
static constexpr uint8_t CMD_DATA_1 = 0xB1;
static constexpr uint8_t CMD_DATA_N = 0xB3;
static constexpr uint8_t CMD_TABLE = 0xBF;

struct Frame {
  uint8_t data[MAX_FRAME];
  uint8_t len{0};
};

inline bool crc_ok(const uint8_t *data, size_t len) {
  if (len < MIN_FRAME)
    return false;
  uint16_t crc = crc16_kermit(data, len - 2);
  return data[len - 2] == (crc & 0xFF) && data[len - 1] == (crc >> 8);
}

// Builds a complete frame (LEN and CRC filled in). Returns false, with an empty frame, if it doesn't fit.
inline bool build_frame(Frame &frame, uint8_t da, uint8_t sa, uint8_t cmd, uint8_t dsl, uint8_t ssk,
                        const uint8_t *payload, size_t payload_len) {
  const size_t len = MIN_FRAME + payload_len;
  frame.len = 0;
  if (len > MAX_FRAME)
    return false;
  uint8_t *d = frame.data;
  d[POS_DA] = da;
  d[POS_SA] = sa;
  d[POS_CMD] = cmd;
  d[POS_LEN] = static_cast<uint8_t>(len);
  d[POS_DSL] = dsl;
  d[POS_SSK] = ssk;
  if (payload_len > 0)
    std::memcpy(d + HEADER, payload, payload_len);
  uint16_t crc = crc16_kermit(d, len - 2);
  d[len - 2] = crc & 0xFF;
  d[len - 1] = crc >> 8;
  frame.len = static_cast<uint8_t>(len);
  return true;
}

// Cuts the received byte stream into frames, by the length in byte 3.
//
// The master sends a frame without pauses and leaves seconds between polls, so a pause inside a frame means we
// lost sync: the partial frame is dropped and the next byte starts a new one. The same happens to a length outside
// MIN_FRAME..MAX_FRAME. Dropped bytes are counted, and the last batch is kept for the log.
class FrameReader {
 public:
  enum class Result : uint8_t {
    NONE,       // byte stored, frame not complete yet
    FRAME,      // frame complete, CRC good: frame()/len()
    CRC_ERROR,  // frame complete by its length, CRC wrong: frame()/len() for the log
    BAD_LENGTH  // byte 3 is no valid length; the bytes so far were dropped
  };

  explicit FrameReader(uint32_t gap_ms = 50) : gap_ms_(gap_ms) {}

  Result feed(uint8_t byte, uint32_t now_ms) {
    if (this->pos_ > 0 && (this->done_ || now_ms - this->last_ms_ > this->gap_ms_)) {
      if (!this->done_)
        this->drop_();
      this->pos_ = 0;
    }
    this->done_ = false;
    this->last_ms_ = now_ms;
    this->buf_[this->pos_++] = byte;
    if (this->pos_ <= POS_LEN)
      return Result::NONE;
    const uint8_t len = this->buf_[POS_LEN];
    if (len < MIN_FRAME || len > MAX_FRAME) {
      this->drop_();
      this->pos_ = 0;
      return Result::BAD_LENGTH;
    }
    if (this->pos_ < len)
      return Result::NONE;
    this->done_ = true;  // the next byte starts a new frame; until then frame() stays readable
    return crc_ok(this->buf_, len) ? Result::FRAME : Result::CRC_ERROR;
  }

  // The line has been quiet for longer than the gap: a pending partial frame will not complete.
  void expire(uint32_t now_ms) {
    if (this->pos_ > 0 && !this->done_ && now_ms - this->last_ms_ > this->gap_ms_) {
      this->drop_();
      this->pos_ = 0;
    }
  }

  const uint8_t *frame() const { return this->buf_; }
  size_t len() const { return this->pos_; }
  bool in_frame() const { return this->pos_ > 0 && !this->done_; }
  // The bytes of the most recent drop.
  const uint8_t *last_dropped() const { return this->last_dropped_; }
  size_t last_dropped_len() const { return this->last_dropped_len_; }
  // Bytes dropped since the last call.
  uint32_t take_dropped() {
    uint32_t n = this->dropped_;
    this->dropped_ = 0;
    return n;
  }

 protected:
  void drop_() {
    this->dropped_ += this->pos_;
    std::memcpy(this->last_dropped_, this->buf_, this->pos_);
    this->last_dropped_len_ = this->pos_;
  }

  uint32_t gap_ms_;
  uint8_t buf_[MAX_FRAME];
  size_t pos_{0};
  bool done_{false};
  uint32_t last_ms_{0};
  uint32_t dropped_{0};
  uint8_t last_dropped_[MAX_FRAME];
  size_t last_dropped_len_{0};
};

}  // namespace esphome::kmbus
