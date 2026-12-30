// Host tests for the Modbus RTU frame splitter and read tracker (splitter.h). The frames were captured on
// the Modbus of a Vitocal 222-A: the controller (client) and the outdoor
// unit (server, address 30 = 0x1E).
// Run: tests/run.sh

#include <cstdio>
#include <map>
#include <vector>

#include "../../components/modbus_sniffer/splitter.h"

using namespace esphome::modbus_sniffer;

static int failures = 0;
#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      failures++; \
    } \
  } while (0)

using Bytes = std::vector<uint8_t>;

// Read 0x1003, 1 register, and the reply 0x0000.
static const Bytes READ_1003 = {0x1E, 0x03, 0x10, 0x03, 0x00, 0x01, 0x72, 0xA5};
static const Bytes REPLY_1003 = {0x1E, 0x03, 0x02, 0x00, 0x00, 0x2D, 0x86};
// Read 0x0102, 11 registers, and the reply.
static const Bytes READ_0102 = {0x1E, 0x03, 0x01, 0x02, 0x00, 0x0B, 0xA6, 0x5E};
static const Bytes REPLY_0102 = {0x1E, 0x03, 0x16, 0x02, 0x67, 0x06, 0x8D, 0x00, 0x00, 0x09, 0xD3, 0x07, 0x58, 0x13,
                                 0x4D, 0x04, 0x17, 0x03, 0x26, 0x00, 0x00, 0x00, 0x00, 0x7F, 0xFF, 0x2D, 0xCF};
// A write of 5 registers from 0x0224, and its acknowledgement.
static const Bytes WRITE_0224 = {0x1E, 0x10, 0x02, 0x24, 0x00, 0x05, 0x0A, 0x19, 0x00, 0x80,
                                 0x00, 0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x70, 0x31};
static const Bytes WRITE_ACK = {0x1E, 0x10, 0x02, 0x24, 0x00, 0x05, 0x43, 0xD6};

// Feeds `stream` in chunks of `chunk` bytes and returns the frames and the dropped byte count.
static std::vector<Bytes> split(const Bytes &stream, size_t chunk, uint32_t &dropped) {
  FrameSplitter s;
  std::vector<Bytes> frames;
  dropped = 0;
  for (size_t i = 0; i < stream.size(); i += chunk) {
    const size_t n = std::min(chunk, stream.size() - i);
    s.feed(stream.data() + i, n);
    size_t len;
    while (const uint8_t *f = s.next(len, dropped))
      frames.emplace_back(f, f + len);
  }
  return frames;
}

// `body` with its Modbus CRC appended, low byte first.
static Bytes with_crc(Bytes body) {
  uint16_t crc = 0xFFFF;
  for (uint8_t b : body)
    crc = crc16_modbus_update(crc, b);
  body.push_back(crc & 0xFF);
  body.push_back(crc >> 8);
  return body;
}

static Bytes concat(std::initializer_list<Bytes> parts) {
  Bytes out;
  for (const auto &p : parts)
    out.insert(out.end(), p.begin(), p.end());
  return out;
}

int main() {
  printf("modbus_sniffer splitter\n");

  // The CRC over a frame with its CRC appended is 0.
  for (const Bytes *f : {&READ_1003, &REPLY_1003, &READ_0102, &REPLY_0102, &WRITE_0224, &WRITE_ACK}) {
    uint16_t crc = 0xFFFF;
    for (uint8_t b : *f)
      crc = crc16_modbus_update(crc, b);
    CHECK(crc == 0);
  }

  // Back to back, in any chunk size, every frame comes out whole.
  const Bytes stream = concat({READ_1003, REPLY_1003, WRITE_0224, WRITE_ACK, READ_0102, REPLY_0102});
  for (size_t chunk : {1, 3, 7, 64, 512}) {
    uint32_t dropped;
    const auto frames = split(stream, chunk, dropped);
    CHECK(frames.size() == 6);
    CHECK(dropped == 0);
    if (frames.size() == 6) {
      CHECK(frames[0] == READ_1003);
      CHECK(frames[1] == REPLY_1003);
      CHECK(frames[2] == WRITE_0224);
      CHECK(frames[3] == WRITE_ACK);
      CHECK(frames[4] == READ_0102);
      CHECK(frames[5] == REPLY_0102);
    }
  }

  // Joining the bus mid-frame: the tail of a frame is junk. It stays until more than the longest frame is waiting,
  // then goes byte by byte, and the frames after it come out.
  {
    Bytes s = Bytes(REPLY_0102.begin() + 5, REPLY_0102.end());
    for (int i = 0; i < 12; i++)
      s = concat({s, READ_0102, REPLY_0102});
    uint32_t dropped;
    const auto frames = split(s, 64, dropped);
    CHECK(dropped == REPLY_0102.size() - 5);
    CHECK(frames.size() == 24);
    if (!frames.empty())
      CHECK(frames.back() == REPLY_0102);
  }

  // A frame whose CRC high byte is 0x00: after its CRC low byte the running CRC is already 0, so "shortest run with
  // CRC 0" would cut it a byte short. The structure gives the right length. Constructed: a 1-register reply.
  {
    Bytes reply;
    for (uint32_t v = 0; v <= 0xFFFF && reply.empty(); v++) {
      const Bytes f = with_crc({0x1E, 0x03, 0x02, static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)});
      if (f.back() == 0x00)
        reply = f;
    }
    CHECK(!reply.empty());
    const Bytes write6 = with_crc({0x1E, 0x06, 0x02, 0x16, 0x00, 0x50});
    const Bytes exception = with_crc({0x1E, 0x83, 0x02});
    const Bytes s = concat({READ_1003, reply, write6, write6, exception, READ_0102, REPLY_0102});
    for (size_t chunk : {1, 5, 64}) {
      uint32_t dropped;
      const auto frames = split(s, chunk, dropped);
      CHECK(dropped == 0);
      CHECK(frames.size() == 7);
      if (frames.size() == 7) {
        CHECK(frames[1] == reply);
        CHECK(frames[2] == write6 && frames[3] == write6);
        CHECK(frames[4] == exception);
        CHECK(frames[6] == REPLY_0102);
      }
    }
    // A function code we don't know is still found by its CRC.
    const Bytes odd = with_crc({0x1E, 0x2B, 0x0E, 0x01, 0x00});
    uint32_t dropped;
    const auto frames = split(concat({odd, READ_1003}), 3, dropped);
    CHECK(frames.size() == 2 && frames[0] == odd && dropped == 0);
  }

  // The tracker pairs a read with its reply.
  {
    ReadTracker t;
    std::map<uint16_t, uint16_t> regs;
    auto keep = [&](uint16_t r, uint16_t v) { regs[r] = v; };
    CHECK(!t.feed(REPLY_0102.data(), REPLY_0102.size(), 0, keep));  // a reply without its read
    CHECK(!t.feed(READ_0102.data(), READ_0102.size(), 0, keep));
    CHECK(t.feed(REPLY_0102.data(), REPLY_0102.size(), 10, keep));
    CHECK(regs.size() == 11);
    CHECK(regs[0x0102] == 0x0267);
    CHECK(regs[0x0103] == 0x068D);
    CHECK(regs[0x010C] == 0x7FFF);
    CHECK(!t.feed(REPLY_0102.data(), REPLY_0102.size(), 20, keep));  // used up
    CHECK(!t.feed(READ_1003.data(), READ_1003.size(), 30, keep));
    CHECK(t.feed(REPLY_1003.data(), REPLY_1003.size(), 40, keep));
    CHECK(regs.count(0x1003) == 1 && regs[0x1003] == 0);
  }

  // A lost or failed reply can't pair a later reply with the wrong read.
  {
    ReadTracker t;
    std::map<uint16_t, uint16_t> regs;
    auto keep = [&](uint16_t r, uint16_t v) { regs[r] = v; };
    const Bytes exception = with_crc({0x1E, 0x83, 0x02});
    // Read A, an exception, then (read B lost) reply B with the same count: not decoded as A.
    t.feed(READ_0102.data(), READ_0102.size(), 0, keep);
    t.feed(exception.data(), exception.size(), 10, keep);
    CHECK(!t.feed(REPLY_0102.data(), REPLY_0102.size(), 20, keep));
    // Read A, its reply lost, a write in between, then a reply: not decoded.
    t.feed(READ_0102.data(), READ_0102.size(), 100, keep);
    t.feed(WRITE_0224.data(), WRITE_0224.size(), 110, keep);
    CHECK(!t.feed(REPLY_0102.data(), REPLY_0102.size(), 120, keep));
    // A reply long after its read: not decoded.
    t.feed(READ_0102.data(), READ_0102.size(), 1000, keep);
    CHECK(!t.feed(REPLY_0102.data(), REPLY_0102.size(), 1000 + ReadTracker::REPLY_WINDOW_MS + 1, keep));
    // Across the millis() wrap it still pairs.
    t.feed(READ_0102.data(), READ_0102.size(), 0xFFFFFFF0u, keep);
    CHECK(t.feed(REPLY_0102.data(), REPLY_0102.size(), 0x10, keep));
    CHECK(regs.size() == 11);
  }

  if (failures == 0)
    printf("  all passed\n");
  return failures == 0 ? 0 : 1;
}
