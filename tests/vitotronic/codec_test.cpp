// Host tests for the Vitotronic's pure code: value fields (codec.h), P300 telegrams (p300.h) and
// weekly programmes (schedule.h), with blocks as a Vitotronic 200 WO1C (0x204D) returns them.
// Run: tests/run.sh

#include <cstdio>
#include <cstring>
#include <set>
#include <string>
#include <vector>

#include "../../components/vitotronic/codec.h"
#include "../../components/vitotronic/p300.h"
#include "../../components/vitotronic/schedule.h"

using namespace esphome::vitotronic;

static int failures = 0;
#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      failures++; \
    } \
  } while (0)

static P300Reader::Result feed_all(P300Reader &r, const std::vector<uint8_t> &bytes) {
  P300Reader::Result res = P300Reader::MORE;
  for (uint8_t b : bytes) {
    res = r.feed(b);
    if (res != P300Reader::MORE)
      break;
  }
  return res;
}

static void test_values() {
  printf("values: little-endian integers, signed and unsigned\n");
  const uint8_t d[] = {0xC6, 0xFF, 0x34, 0x12};
  CHECK(decode_value(ValueType::U8, d) == 0xC6);
  CHECK(decode_value(ValueType::S8, d) == -58);
  CHECK(decode_value(ValueType::U16, d) == 0xFFC6);
  CHECK(decode_value(ValueType::S16, d) == -58);  // -5.8 degC at scale 0.1
  CHECK(decode_value(ValueType::U32, d) == 0x1234FFC6);
  const uint8_t neg[] = {0xFE, 0xFF, 0xFF, 0xFF};
  CHECK(decode_value(ValueType::S32, neg) == -2);
  CHECK(decode_value(ValueType::U32, neg) == 0xFFFFFFFE);

  uint8_t out[4] = {};
  encode_value(ValueType::S16, -58, out);
  CHECK(out[0] == 0xC6 && out[1] == 0xFF && out[2] == 0);
  encode_value(ValueType::U32, 17589, out);  // compressor starts
  CHECK(decode_value(ValueType::U32, out) == 17589);

  CHECK(value_fits(ValueType::U8, 255) && !value_fits(ValueType::U8, 256) && !value_fits(ValueType::U8, -1));
  CHECK(value_fits(ValueType::S8, -128) && !value_fits(ValueType::S8, 128));
  CHECK(value_fits(ValueType::S16, -32768) && !value_fits(ValueType::S16, 32768));
  CHECK(value_fits(ValueType::U32, 0xFFFFFFFFLL) && !value_fits(ValueType::U32, 0x100000000LL));
}

static void test_bits() {
  printf("bits: MSB-first, block-absolute, neighbours untouched\n");
  // Outside temperature 0x01C1 (length 3): s16 value, sensor status in bits 20..23.
  uint8_t block[] = {0x3B, 0x00, 0x00};
  CHECK(extract_bits(block, 20, 4) == 0);
  block[2] = 0x06;  // status 6 = sensor not available
  CHECK(extract_bits(block, 20, 4) == 6);
  CHECK(extract_bits(block, 16, 4) == 0);
  CHECK(extract_bits(block, 0, 8) == 0x3B);

  uint8_t b[] = {0xFF, 0x00};
  insert_bits(b, 4, 8, 0x0A);  // spans both bytes
  CHECK(b[0] == 0xF0 && b[1] == 0xA0);
  CHECK(extract_bits(b, 4, 8) == 0x0A);
  insert_bits(b, 4, 8, 0xFF);
  CHECK(b[0] == 0xFF && b[1] == 0xF0);

  FieldSpec status{0, ValueType::U8, 20, 4};
  CHECK(status.end() == 3);
  CHECK(status.fits(15) && !status.fits(16) && !status.fits(-1));
  FieldSpec temp{0, ValueType::S16, 0, 0};
  CHECK(temp.end() == 2);
  uint8_t t[] = {0x00, 0x00, 0x06};
  temp.encode(t, -58);
  CHECK(temp.decode(t) == -58 && t[2] == 0x06);
  FieldSpec at_offset{2, ValueType::U8, 0, 0};
  CHECK(at_offset.end() == 3 && at_offset.decode(t) == 6);
}

static void test_clock() {
  printf("clock: BCD with Monday = 0\n");
  // Tuesday 2026-10-06 11:15:43, in the form of 0x08E0.
  const uint8_t raw[] = {0x20, 0x26, 0x10, 0x06, 0x01, 0x11, 0x15, 0x43};
  ClockTime t;
  CHECK(decode_clock(raw, t));
  CHECK(t.year == 2026 && t.month == 10 && t.day == 6 && t.weekday == 1);
  CHECK(t.hour == 11 && t.minute == 15 && t.second == 43);
  uint8_t back[CLOCK_LENGTH];
  encode_clock(t, back);
  CHECK(memcmp(raw, back, CLOCK_LENGTH) == 0);
  const uint8_t not_bcd[] = {0x20, 0x26, 0x1A, 0x06, 0x01, 0x11, 0x15, 0x43};
  CHECK(!decode_clock(not_bcd, t));
}

static void test_requests() {
  printf("p300: request telegrams\n");
  uint8_t f[P300_MAX_TELEGRAM];
  // Identity read: 41 05 00 01 00 F8 04 02.
  size_t n = p300_build_request(P300_FUNC_READ, 0x00F8, 4, nullptr, f);
  const uint8_t identity[] = {0x41, 0x05, 0x00, 0x01, 0x00, 0xF8, 0x04, 0x02};
  CHECK(n == sizeof(identity) && memcmp(f, identity, n) == 0);
  // Write HC1 normal room temperature 0x2000 = 20.
  const uint8_t value[] = {20};
  n = p300_build_request(P300_FUNC_WRITE, 0x2000, 1, value, f);
  const uint8_t write[] = {0x41, 0x06, 0x00, 0x02, 0x20, 0x00, 0x01, 0x14, 0x3D};
  CHECK(n == sizeof(write) && memcmp(f, write, n) == 0);
  // A full 32-byte write still fits the buffer.
  uint8_t big[P300_MAX_DATA];
  memset(big, 0xAA, sizeof(big));
  n = p300_build_request(P300_FUNC_WRITE, 0x1234, P300_MAX_DATA, big, f);
  CHECK(n == P300_MAX_TELEGRAM && f[1] == 5 + P300_MAX_DATA);
  CHECK(f[n - 1] == p300_checksum(f, n - 1));
}

static void test_responses() {
  printf("p300: receiving responses\n");
  // Identity response 20 4D 00 2A, with noise before the start byte.
  {
    P300Reader r;
    std::vector<uint8_t> t = {0x41, 0x09, 0x01, 0x01, 0x00, 0xF8, 0x04, 0x20, 0x4D, 0x00, 0x2A};
    t.push_back(p300_checksum(t.data(), t.size()));
    t.insert(t.begin(), {0x05, 0xFF});
    CHECK(feed_all(r, t) == P300Reader::DONE);
    CHECK(r.type() == P300_TYPE_RESPONSE && r.func() == P300_FUNC_READ && r.address() == 0x00F8);
    CHECK(r.data_length() == 4 && r.data()[0] == 0x20 && r.data()[1] == 0x4D);
    CHECK(r.is_complete_response(4));
    CHECK(!r.is_complete_response(2));
  }
  // Write acknowledgement carries no data.
  {
    P300Reader r;
    std::vector<uint8_t> t = {0x41, 0x05, 0x01, 0x02, 0x20, 0x00, 0x01};
    t.push_back(p300_checksum(t.data(), t.size()));
    CHECK(feed_all(r, t) == P300Reader::DONE);
    CHECK(r.is_complete_response(1));
  }
  // Error telegram: the controller refuses the address.
  {
    P300Reader r;
    std::vector<uint8_t> t = {0x41, 0x05, 0x03, 0x01, 0x7F, 0xFF, 0x02};
    t.push_back(p300_checksum(t.data(), t.size()));
    CHECK(feed_all(r, t) == P300Reader::DONE);
    CHECK(!r.is_complete_response(2));
  }
  // Read response whose LEN does not match N.
  {
    P300Reader r;
    std::vector<uint8_t> t = {0x41, 0x06, 0x01, 0x01, 0x00, 0x50, 0x02, 0x11};
    t.push_back(p300_checksum(t.data(), t.size()));
    CHECK(feed_all(r, t) == P300Reader::DONE);
    CHECK(!r.is_complete_response(2));
  }
  // Corrupted byte.
  {
    P300Reader r;
    std::vector<uint8_t> t = {0x41, 0x06, 0x01, 0x01, 0x00, 0x50, 0x01, 0x11};
    t.push_back(p300_checksum(t.data(), t.size()) ^ 0x01);
    CHECK(feed_all(r, t) == P300Reader::BAD_CHECKSUM);
  }
  // LEN out of range is rejected right away, before any buffer overrun.
  {
    P300Reader r;
    CHECK(feed_all(r, {0x41, 0x04}) == P300Reader::BAD_LENGTH);
    r.reset();
    CHECK(feed_all(r, {0x41, P300_MAX_DATA + 6}) == P300Reader::BAD_LENGTH);
    r.reset();
    CHECK(feed_all(r, {0x41, P300_MAX_DATA + 5}) == P300Reader::MORE);
  }
  // Feeding on after a result without reset() cannot run past the buffer.
  {
    P300Reader r;
    std::vector<uint8_t> t = {0x41, 0x06, 0x01, 0x01, 0x00, 0x50, 0x01, 0x11};
    t.push_back(p300_checksum(t.data(), t.size()) ^ 0x01);
    CHECK(feed_all(r, t) == P300Reader::BAD_CHECKSUM);
    for (int i = 0; i < 100; i++)
      r.feed(0x41);
    CHECK(r.feed(0x41) == P300Reader::BAD_LENGTH);
  }
  // The largest possible response is accepted.
  {
    P300Reader r;
    std::vector<uint8_t> t = {0x41, P300_MAX_DATA + 5, 0x01, 0x01, 0x92, 0xE0, P300_MAX_DATA};
    t.insert(t.end(), P300_MAX_DATA, 0x55);
    t.push_back(p300_checksum(t.data(), t.size()));
    CHECK(feed_all(r, t) == P300Reader::DONE && r.is_complete_response(P300_MAX_DATA));
  }
}

static void test_schedule() {
  printf("schedule: decode, encode, parse\n");
  CHECK(schedule_decode_time(0xC0) == 24 * 60);
  CHECK(schedule_decode_time(0x2B) == 5 * 60 + 30);
  CHECK(schedule_encode_time(5 * 60 + 30) == 0x2B);
  CHECK(schedule_encode_time(24 * 60) == 0xC0);

  // A DHW day: all day Standard, 05:30-08:30 setpoint 2.
  const uint8_t dhw[SCHEDULE_BLOCK] = {0x00, 0xC0, 0x02, 0x2B, 0x43, 0x03};
  auto used = schedule_decode(dhw);
  CHECK(used.size() == 2);
  CHECK(used[0].start == 0 && used[0].end == 1440 && used[0].level == 2);
  CHECK(used[1].start == 330 && used[1].end == 510 && used[1].level == 3);
  CHECK(schedule_decode(dhw, true).size() == SCHEDULE_WINDOWS);
  CHECK(schedule_filler(dhw) == 0);

  // HC1 fills unused windows with level 1; a rewrite keeps that.
  uint8_t hc1[SCHEDULE_BLOCK];
  for (uint8_t i = 0; i < SCHEDULE_WINDOWS; i++) {
    hc1[3 * i] = 0;
    hc1[3 * i + 1] = 0;
    hc1[3 * i + 2] = 1;
  }
  hc1[0] = 0x30;
  hc1[1] = 0xB0;
  hc1[2] = 2;
  CHECK(schedule_filler(hc1) == 1);

  std::set<uint8_t> levels = {0, 1, 2, 3};
  auto ok = [&](uint8_t level) { return levels.count(level) > 0; };
  std::vector<TimeWindow> w;
  CHECK(schedule_parse("00:00-24:00=2, 05:30-08:30=3", ok, w).empty());
  uint8_t block[SCHEDULE_BLOCK];
  schedule_encode(w, 0, block);
  CHECK(memcmp(block, dhw, SCHEDULE_BLOCK) == 0);

  w.clear();
  CHECK(schedule_parse(" 06:00 - 22:00 = 2 ", ok, w).empty() && w.size() == 1);
  schedule_encode(w, schedule_filler(hc1), block);
  CHECK(memcmp(block, hc1, SCHEDULE_BLOCK) == 0);

  w.clear();
  CHECK(schedule_parse("", ok, w).empty() && w.empty());
  CHECK(schedule_parse(" , ", ok, w).empty() && w.empty());

  auto error = [&](const std::string &spec) {
    std::vector<TimeWindow> tmp;
    return schedule_parse(spec, ok, tmp);
  };
  CHECK(error("05:35-06:00=2").find("steps of 10") != std::string::npos);
  CHECK(error("24:00-24:00=2").find("steps of 10") != std::string::npos);
  CHECK(error("23:00-24:10=2").find("steps of 10") != std::string::npos);
  CHECK(error("08:00-06:00=2").find("start must be before end") != std::string::npos);
  CHECK(error("06:00-08:00=4").find("does not exist") != std::string::npos);
  CHECK(error("06:00-08:00=300").find("does not exist") != std::string::npos);
  CHECK(error("06:00-08:00").find("cannot read") != std::string::npos);
  CHECK(error("06:00-08:00=2 x").find("cannot read") != std::string::npos);
  CHECK(error("0:00-1:00=1,1:00-2:00=1,2:00-3:00=1,3:00-4:00=1,4:00-5:00=1,5:00-6:00=1,6:00-7:00=1,"
              "7:00-8:00=1,8:00-9:00=1")
            .find("at most 8") != std::string::npos);
}

int main() {
  test_values();
  test_bits();
  test_clock();
  test_requests();
  test_responses();
  test_schedule();
  printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures ? 1 : 0;
}
