#pragma once

// Value encodings of Vitotronic datapoints. Pure C++ without ESPHome dependencies, so the host
// tests (tests/vitotronic/codec_test.cpp) can check it.

#include <climits>
#include <cstdint>

namespace esphome::vitotronic {

// Integer encodings used by Vitotronic datapoints (little-endian on the wire).
enum class ValueType : uint8_t { U8, S8, U16, S16, U32, S32 };

inline uint8_t value_type_length(ValueType type) {
  switch (type) {
    case ValueType::U8:
    case ValueType::S8:
      return 1;
    case ValueType::U16:
    case ValueType::S16:
      return 2;
    default:
      return 4;
  }
}

inline int64_t decode_value(ValueType type, const uint8_t *d) {
  switch (type) {
    case ValueType::U8:
      return d[0];
    case ValueType::S8:
      return (int8_t) d[0];
    case ValueType::U16:
      return (uint16_t) (d[0] | (d[1] << 8));
    case ValueType::S16:
      return (int16_t) (d[0] | (d[1] << 8));
    case ValueType::U32:
      return (uint32_t) (d[0] | (d[1] << 8) | (d[2] << 16) | ((uint32_t) d[3] << 24));
    case ValueType::S32:
      return (int32_t) (d[0] | (d[1] << 8) | (d[2] << 16) | ((uint32_t) d[3] << 24));
  }
  return 0;
}

// Bit fields, numbered MSB-first within each byte, counted from the
// start of the block (bit 0 is the top bit of byte 0; bit 20 is bit 3 of byte 2 in LSB terms).
inline uint32_t extract_bits(const uint8_t *block, uint16_t bit_start, uint8_t bit_length) {
  uint32_t value = 0;
  for (uint16_t k = bit_start; k < bit_start + bit_length; k++)
    value = (value << 1) | ((block[k / 8] >> (7 - (k % 8))) & 1);
  return value;
}

// Inverse of extract_bits(): writes `value` into the field and leaves every other bit alone.
inline void insert_bits(uint8_t *block, uint16_t bit_start, uint8_t bit_length, uint32_t value) {
  for (uint8_t k = 0; k < bit_length; k++) {
    uint16_t index = bit_start + k;
    uint8_t mask = 1 << (7 - (index % 8));
    if ((value >> (bit_length - 1 - k)) & 1) {
      block[index / 8] |= mask;
    } else {
      block[index / 8] &= ~mask;
    }
  }
}

inline void encode_value(ValueType type, int64_t value, uint8_t *d) {
  uint32_t u = (uint32_t) value;
  for (uint8_t i = 0; i < value_type_length(type); i++)
    d[i] = (u >> (8 * i)) & 0xFF;
}

inline bool value_fits(ValueType type, int64_t v) {
  switch (type) {
    case ValueType::U8:
      return v >= 0 && v <= 0xFF;
    case ValueType::S8:
      return v >= -128 && v <= 127;
    case ValueType::U16:
      return v >= 0 && v <= 0xFFFF;
    case ValueType::S16:
      return v >= -32768 && v <= 32767;
    case ValueType::U32:
      return v >= 0 && v <= 0xFFFFFFFFLL;
    case ValueType::S32:
      return v >= INT32_MIN && v <= INT32_MAX;
  }
  return false;
}

// Where an entity finds its value inside a block read: a whole integer at a byte offset, or a
// bit field when bit_length > 0.
struct FieldSpec {
  uint8_t offset{0};
  ValueType type{ValueType::U8};
  uint16_t bit_start{0};
  uint8_t bit_length{0};

  uint8_t end() const {
    return this->bit_length > 0 ? (this->bit_start + this->bit_length + 7) / 8
                                : this->offset + value_type_length(this->type);
  }
  int64_t decode(const uint8_t *block) const {
    if (this->bit_length > 0)
      return extract_bits(block, this->bit_start, this->bit_length);
    return decode_value(this->type, block + this->offset);
  }
  bool fits(int64_t value) const {
    if (this->bit_length > 0)
      return value >= 0 && value < (int64_t(1) << this->bit_length);
    return value_fits(this->type, value);
  }
  // Patches the field inside a copy of the current block.
  void encode(uint8_t *block, int64_t value) const {
    if (this->bit_length > 0) {
      insert_bits(block, this->bit_start, this->bit_length, (uint32_t) value);
    } else {
      encode_value(this->type, value, block + this->offset);
    }
  }
};

// The controller clock (0x08E0): 8 BCD bytes YY YY MM DD weekday HH MM SS, weekday 0 = Monday.
static constexpr uint8_t CLOCK_LENGTH = 8;

struct ClockTime {
  int year;
  int month;
  int day;
  int weekday;  // 0 = Monday
  int hour;
  int minute;
  int second;
};

// False when a byte is not BCD: then the block is not a clock reading.
inline bool decode_clock(const uint8_t *d, ClockTime &t) {
  int v[CLOCK_LENGTH];
  for (uint8_t i = 0; i < CLOCK_LENGTH; i++) {
    if ((d[i] >> 4) > 9 || (d[i] & 0xF) > 9)
      return false;
    v[i] = (d[i] >> 4) * 10 + (d[i] & 0xF);
  }
  t = ClockTime{v[0] * 100 + v[1], v[2], v[3], v[4], v[5], v[6], v[7]};
  return true;
}

inline void encode_clock(const ClockTime &t, uint8_t *d) {
  const int fields[CLOCK_LENGTH] = {t.year / 100, t.year % 100, t.month, t.day, t.weekday, t.hour, t.minute, t.second};
  for (uint8_t i = 0; i < CLOCK_LENGTH; i++)
    d[i] = (fields[i] / 10) << 4 | (fields[i] % 10);
}

}  // namespace esphome::vitotronic
