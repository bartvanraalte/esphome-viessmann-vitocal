// Host tests for the KM-BUS framing (codec.h) and the Vitotrol 200-A role (vitotrol.h). Every frame below is a
// capture, unless marked otherwise; the comment names the source.
// Run: tests/run.sh

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "../../components/kmbus/codec.h"
#include "../../components/kmbus/ea1.h"
#include "../../components/kmbus/vitotrol.h"

using namespace esphome::kmbus;

static int failures = 0;
#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      failures++; \
    } \
  } while (0)

using Bytes = std::vector<uint8_t>;

static Bytes bytes(const Frame &f) { return Bytes(f.data, f.data + f.len); }

// Captured on a WO1C with coding 2003 = 1: the master asks Vitotrol slot 1 for its ID every ~10 s.
static const Bytes ID_POLL = {0x11, 0x00, 0x33, 0x0A, 0x01, 0x01, 0xF8, 0x04, 0x49, 0xEF};
// WiFiVitotrol #29 (Vitodens, working link): the master reads register 0x00 after the ID, then pings.
static const Bytes READ_00 = {0x11, 0x00, 0x31, 0x09, 0x01, 0x01, 0x00, 0xEE, 0x4F};
static const Bytes PING = {0x11, 0x00, 0x00, 0x08, 0x01, 0x01, 0x08, 0x88};
static const Bytes PONG = {0x00, 0x11, 0x80, 0x08, 0x01, 0x01, 0xF9, 0x5C};
// WiFiVitotrol #29: the master writes table 0x19 to the Vitotrol (WiFiVitotrol pongs it; we don't).
static const Bytes TABLE_19 = {0x11, 0x00, 0xBF, 0x0B, 0x01, 0x01, 0x19, 0x57, 0x2D, 0x83, 0xBC};
// Captured on a WO1C: the master writes table 0x1D; with the EA1 on the bus its next frame follows ~20 ms later.
static const Bytes TABLE_1D = {0x11, 0x00, 0xBF, 0x15, 0x01, 0x01, 0x1D, 0xAA, 0xAA, 0xAA, 0xAA, 0xAA,
                               0xAA, 0xBD, 0xAA, 0xAA, 0xAA, 0x6E, 0xAA, 0x83, 0xE7};
// Captured on a WO1C: a 0x3F table request with the 0x34 prefix; answered with a pong.
static const Bytes TABLE_REQUEST = {0x11, 0x00, 0x3F, 0x0F, 0x01, 0x01, 0x34, 0xA8,
                                    0xA8, 0xAD, 0x62, 0xAB, 0xCA, 0x64, 0xA2};
// openv #387: ID polls for Vitotrol slot 2 and a Vitocom; not ours.
static const Bytes ID_POLL_SLOT_2 = {0x11, 0x00, 0x33, 0x0A, 0x02, 0x01, 0xF8, 0x04, 0x84, 0xCA};
static const Bytes PING_SLOT_2 = {0x11, 0x00, 0x00, 0x08, 0x02, 0x01, 0x60, 0xA2};  // openv #387
static const Bytes VITOCOM = {0x20, 0x00, 0xB3, 0x0C, 0xEE, 0x01, 0x10, 0xCB, 0x11, 0xBC, 0x53, 0x12};  // #29
// openv #387: date and time as BCD, broadcast.
static const Bytes BROADCAST = {0xFF, 0x00, 0xB3, 0x16, 0x00, 0x01, 0x01, 0x20, 0x02, 0x18, 0x03,
                                0x09, 0x04, 0x23, 0x05, 0x06, 0x06, 0x06, 0x07, 0x28, 0xC9, 0xB0};

struct Read {
  std::vector<Bytes> frames;
  std::vector<Bytes> crc_errors;
  int bad_length{0};
  FrameReader reader;

  void feed(const Bytes &b, uint32_t start_ms, uint32_t byte_ms = 9) {
    uint32_t t = start_ms;
    for (uint8_t x : b) {
      switch (this->reader.feed(x, t)) {
        case FrameReader::Result::FRAME:
          this->frames.emplace_back(this->reader.frame(), this->reader.frame() + this->reader.len());
          break;
        case FrameReader::Result::CRC_ERROR:
          this->crc_errors.emplace_back(this->reader.frame(), this->reader.frame() + this->reader.len());
          break;
        case FrameReader::Result::BAD_LENGTH:
          this->bad_length++;
          break;
        default:
          break;
      }
      t += byte_ms;
    }
  }
};

static Vitotrol::Reply ask(Vitotrol &v, const Bytes &request, uint32_t now_ms, Bytes &reply) {
  Frame out;
  Vitotrol::Reply r = v.reply(request.data(), request.size(), now_ms, out);
  reply = bytes(out);
  return r;
}

int main() {
  printf("kmbus codec\n");

  // The catalogue check value of CRC-16/KERMIT, and every capture's own CRC.
  const std::string check = "123456789";
  CHECK(crc16_kermit(reinterpret_cast<const uint8_t *>(check.data()), check.size()) == 0x2189);
  for (const Bytes *f : {&ID_POLL, &READ_00, &PING, &PONG, &TABLE_19, &TABLE_1D, &TABLE_REQUEST, &ID_POLL_SLOT_2,
                         &PING_SLOT_2, &VITOCOM, &BROADCAST})
    CHECK(crc_ok(f->data(), f->size()) && (*f)[POS_LEN] == f->size());

  {  // build_frame reproduces a capture.
    Frame f;
    CHECK(build_frame(f, 0x00, 0x11, CMD_PONG, 0x01, 0x01, nullptr, 0));
    CHECK(bytes(f) == PONG);
    uint8_t big[MAX_FRAME] = {};
    CHECK(!build_frame(f, 0x00, 0x11, CMD_DATA_N, 0x01, 0x01, big, MAX_FRAME - MIN_FRAME + 1) && f.len == 0);
  }

  {  // Frames back to back, seconds apart, in one stream.
    Read r;
    r.feed(ID_POLL, 0);
    r.feed(PING, 10000);
    r.feed(BROADCAST, 20000);
    CHECK(r.frames.size() == 3 && r.frames[0] == ID_POLL && r.frames[1] == PING && r.frames[2] == BROADCAST);
    CHECK(r.crc_errors.empty() && r.bad_length == 0 && r.reader.take_dropped() == 0);
  }
  {  // A reply right behind the request (no pause): the length cuts them apart.
    Read r;
    Bytes both = PING;
    both.insert(both.end(), PONG.begin(), PONG.end());
    r.feed(both, 0);
    CHECK(r.frames.size() == 2 && r.frames[0] == PING && r.frames[1] == PONG);
  }
  {  // A flipped bit: a CRC error with the frame for the log, then the next frame is fine.
    Read r;
    Bytes bad = PING;
    bad[6] ^= 0x10;
    r.feed(bad, 0);
    r.feed(PING, 5000);
    CHECK(r.crc_errors.size() == 1 && r.crc_errors[0] == bad);
    CHECK(r.frames.size() == 1 && r.frames[0] == PING);
  }
  {  // Half a frame, then a pause: dropped, and the next frame is read from its start.
    Read r;
    r.feed(Bytes(ID_POLL.begin(), ID_POLL.begin() + 5), 0);
    r.feed(ID_POLL, 1000);
    CHECK(r.frames.size() == 1 && r.frames[0] == ID_POLL);
    CHECK(r.reader.take_dropped() == 5 && r.reader.take_dropped() == 0);
    CHECK(Bytes(r.reader.last_dropped(), r.reader.last_dropped() + r.reader.last_dropped_len()) ==
          Bytes(ID_POLL.begin(), ID_POLL.begin() + 5));
  }
  {  // Half a frame, then silence: expire() drops it.
    Read r;
    r.feed(Bytes(PING.begin(), PING.begin() + 3), 0);
    CHECK(r.reader.in_frame());
    r.reader.expire(30);
    CHECK(r.reader.in_frame());
    r.reader.expire(1000);
    CHECK(!r.reader.in_frame() && r.reader.take_dropped() == 3);
  }
  {  // A length byte that can't be a frame (noise): dropped at once.
    Read r;
    r.feed({0x55, 0x55, 0x55, 0x55}, 0);
    r.feed({0x11, 0x00, 0x00, 0xFF}, 1000);
    CHECK(r.bad_length == 2 && r.frames.empty() && r.reader.take_dropped() == 8);
    r.feed(PING, 2000);
    CHECK(r.frames.size() == 1);
  }

  printf("vitotrol\n");
  {  // ID: class 0x11, id 0x34 (Vitotrol 200-A), serial 00 05. A reply from openv #387 (Vitocal 300-G).
    Vitotrol v;
    Bytes reply;
    CHECK(ask(v, ID_POLL, 0, reply) == Vitotrol::Reply::ID);
    CHECK(reply == Bytes({0x00, 0x11, 0xB3, 0x10, 0x01, 0x01, 0xF8, 0x11, 0xF9, 0x34, 0xFA, 0x00, 0xFB, 0x05, 0x06,
                          0x64}));
    // The same with serial 00 11: WiFiVitotrol #29, after which the master went on to read 0x00 and ping.
    v.set_identity(0x01, 0x34, 0x00, 0x11, 0x12);
    CHECK(ask(v, ID_POLL, 0, reply) == Vitotrol::Reply::ID);
    CHECK(reply == Bytes({0x00, 0x11, 0xB3, 0x10, 0x01, 0x01, 0xF8, 0x11, 0xF9, 0x34, 0xFA, 0x00, 0xFB, 0x11, 0xA3,
                          0x32}));
  }
  {  // Register 0x00: 0x12 as WiFiVitotrol now (#29), 0x01 as in the script of openv #387.
    Vitotrol v;
    Bytes reply;
    CHECK(ask(v, READ_00, 0, reply) == Vitotrol::Reply::REGISTERS);
    CHECK(reply == Bytes({0x00, 0x11, 0xB1, 0x0A, 0x01, 0x01, 0x00, 0x12, 0x19, 0xD5}));
    v.set_identity(0x01, 0x34, 0x00, 0x05, 0x01);
    ask(v, READ_00, 0, reply);
    CHECK(reply == Bytes({0x00, 0x11, 0xB1, 0x0A, 0x01, 0x01, 0x00, 0x01, 0x03, 0xF7}));
  }
  {  // Nothing to send: a ping and a table request get a pong; the master writing to us gets no answer.
    Vitotrol v;
    Bytes reply;
    CHECK(ask(v, PING, 0, reply) == Vitotrol::Reply::PONG && reply == PONG);
    CHECK(ask(v, TABLE_REQUEST, 0, reply) == Vitotrol::Reply::PONG && reply == PONG);
    for (const Bytes *f : {&TABLE_19, &TABLE_1D})
      CHECK(ask(v, *f, 0, reply) == Vitotrol::Reply::WRITE && reply.empty());
  }
  {  // Not ours: other slot, other class, broadcast, a frame from a slave.
    Vitotrol v;
    Bytes reply;
    for (const Bytes *f : {&ID_POLL_SLOT_2, &PING_SLOT_2, &VITOCOM, &BROADCAST, &PONG})
      CHECK(ask(v, *f, 0, reply) == Vitotrol::Reply::NONE && reply.empty());
  }
  {  // Room temperature on the next ping, then every 30 s; pongs in between. WiFiVitotrol #29: 21.0 and 19.0 °C.
    Vitotrol v;
    Bytes reply;
    v.set_room_temperature(21.0f);
    CHECK(ask(v, PING, 1000, reply) == Vitotrol::Reply::ROOM_TEMPERATURE);
    CHECK(reply == Bytes({0x00, 0x11, 0xBF, 0x0C, 0x01, 0x01, 0x20, 0x78, 0xAA, 0xAA, 0xD2, 0x0A}));
    CHECK(ask(v, PING, 11000, reply) == Vitotrol::Reply::PONG);
    CHECK(ask(v, PING, 31000, reply) == Vitotrol::Reply::ROOM_TEMPERATURE);
    v.set_room_temperature(19.0f);  // a change goes out on the next ping
    CHECK(ask(v, PING, 32000, reply) == Vitotrol::Reply::ROOM_TEMPERATURE);
    CHECK(reply == Bytes({0x00, 0x11, 0xBF, 0x0C, 0x01, 0x01, 0x20, 0x14, 0xAA, 0xAA, 0x3C, 0xAA}));
    v.set_room_temperature(19.04f);  // same 0.1 °C: no change
    CHECK(ask(v, PING, 33000, reply) == Vitotrol::Reply::PONG);
    CHECK(std::fabs(v.room_temperature() - 19.0f) < 0.01f);
  }
  {  // Above 25.5 °C the high byte is 1 (WiFiVitotrol's split). Built, not captured.
    Vitotrol v;
    Bytes reply;
    v.set_room_temperature(25.6f);  // 256 = 0x0100
    ask(v, PING, 0, reply);
    CHECK(reply.size() == 12 && reply[7] == (0x00 ^ 0xAA) && reply[8] == (0x01 ^ 0xAA) && crc_ok(reply.data(), 12));
  }
  {  // Never outside 10–30 °C: out of range clears the value, and nothing but pongs go out.
    Vitotrol v;
    Bytes reply;
    for (float t : {9.9f, 30.1f, NAN, -5.0f, 85.0f}) {
      v.set_room_temperature(t);
      v.set_desired_temperature(t);
      CHECK(ask(v, PING, 100000, reply) == Vitotrol::Reply::PONG);
      CHECK(std::isnan(v.room_temperature()));
    }
    v.set_room_temperature(10.0f);
    CHECK(ask(v, PING, 0, reply) == Vitotrol::Reply::ROOM_TEMPERATURE);
    v.set_room_temperature(31.0f);
    CHECK(ask(v, PING, 100000, reply) == Vitotrol::Reply::PONG);
  }
  {  // Desired temperature: once per change, after the room temperature. Form from WiFiVitotrol, not captured.
    Vitotrol v;
    Bytes reply;
    v.set_room_temperature(20.5f);
    v.set_desired_temperature(20.9f);  // whole degrees, rounded down
    CHECK(ask(v, PING, 0, reply) == Vitotrol::Reply::ROOM_TEMPERATURE);
    CHECK(ask(v, PING, 1000, reply) == Vitotrol::Reply::DESIRED_TEMPERATURE);
    CHECK(reply == Bytes({0x00, 0x11, 0xBF, 0x0E, 0x01, 0x01, 0x15, 0x0C ^ 0xAA, 0x01 ^ 0xAA, 0xCD ^ 0xAA, 20 ^ 0xAA,
                          0x00 ^ 0xAA, reply[12], reply[13]}));
    CHECK(crc_ok(reply.data(), reply.size()));
    CHECK(ask(v, PING, 2000, reply) == Vitotrol::Reply::PONG);
    v.resend();  // after a silent spell both go out again
    CHECK(ask(v, PING, 3000, reply) == Vitotrol::Reply::ROOM_TEMPERATURE);
    CHECK(ask(v, PING, 4000, reply) == Vitotrol::Reply::DESIRED_TEMPERATURE);
    v.set_desired_temperature(20.5f);  // still 20: nothing new to send
    CHECK(ask(v, PING, 5000, reply) == Vitotrol::Reply::PONG);
    v.set_desired_temperature(21.5f);  // a thermostat at 21.5 asks for 21
    CHECK(ask(v, PING, 6000, reply) == Vitotrol::Reply::DESIRED_TEMPERATURE);
    CHECK(reply[10] == (21 ^ 0xAA));
  }
  {  // Reads beyond the ID: zeros, addresses wrap like a byte; too many bytes for one frame: no answer.
    Vitotrol v;
    Frame out;
    Frame req;
    const uint8_t read[] = {0xFE, 0x03};
    build_frame(req, 0x11, 0x00, CMD_READ_N, 0x01, 0x01, read, sizeof(read));
    CHECK(v.reply(req.data, req.len, 0, out) == Vitotrol::Reply::REGISTERS);
    CHECK(out.len == 8 + 6 && out.data[6] == 0xFE && out.data[8] == 0xFF && out.data[10] == 0x00 &&
          out.data[11] == 0x12);
    const uint8_t too_many[] = {0x00, 21};
    build_frame(req, 0x11, 0x00, CMD_READ_N, 0x01, 0x01, too_many, sizeof(too_many));
    CHECK(v.reply(req.data, req.len, 0, out) == Vitotrol::Reply::NONE && out.len == 0);
  }

  {  // EA1: the master's poll with coding 7010 = 1. Class 04 in F8, the rest 0 until set; set registers come back.
    const Bytes ea1_poll = {0x04, 0x00, 0x33, 0x0A, 0x12, 0x01, 0xF8, 0x08, 0x50, 0x0F};
    CHECK(crc_ok(ea1_poll.data(), ea1_poll.size()));
    Ea1 ea1;
    Frame out;
    CHECK(ea1.reply(ea1_poll.data(), ea1_poll.size(), out) == Ea1::Reply::ID);
    CHECK(crc_ok(out.data, out.len) && out.len == 8 + 16 && out.data[POS_DA] == 0x00 && out.data[POS_SA] == 0x04 &&
          out.data[POS_CMD] == CMD_DATA_N && out.data[POS_DSL] == 0x12);
    CHECK(out.data[6] == 0xF8 && out.data[7] == 0x04 && out.data[8] == 0xF9 && out.data[9] == 0x00 &&
          out.data[18] == 0xFE && out.data[20] == 0xFF && out.data[21] == 0x00);
    ea1.set_register(0xF9, 0x5A);
    ea1.set_register(0xFF, 0x01);
    CHECK(ea1.reply(ea1_poll.data(), ea1_poll.size(), out) == Ea1::Reply::ID && out.data[9] == 0x5A &&
          out.data[21] == 0x01 && crc_ok(out.data, out.len));
    Frame ping;
    build_frame(ping, 0x04, 0x00, CMD_PING, 0x12, 0x01, nullptr, 0);
    CHECK(ea1.reply(ping.data, ping.len, out) == Ea1::Reply::PONG && out.len == MIN_FRAME &&
          out.data[POS_SA] == 0x04 && out.data[POS_CMD] == CMD_PONG);
    // A write from the master: stored, not answered (the master moves on and a pong would collide).
    const Bytes ea1_write = {0x04, 0x00, 0xB3, 0x0C, 0x12, 0x01, 0x02, 0x07, 0x10, 0x01, 0, 0};
    Frame w;
    build_frame(w, 0x04, 0x00, CMD_DATA_N, 0x12, 0x01, ea1_write.data() + 6, 4);
    CHECK(ea1.reply(w.data, w.len, out) == Ea1::Reply::NONE && out.len == 0);
    CHECK(ea1.get_register(0x02) == 0x07 && ea1.get_register(0x10) == 0x01);
    // A table from the master is a write too: no pong to collide with its next frame.
    Frame table;
    const uint8_t table_data[] = {0x1D, 0xAA, 0xAA};
    build_frame(table, 0x04, 0x00, CMD_TABLE, 0x12, 0x01, table_data, sizeof(table_data));
    CHECK(ea1.reply(table.data, table.len, out) == Ea1::Reply::NONE && out.len == 0);
    // Not ours: the Vitotrol's poll, another slot.
    CHECK(ea1.reply(ID_POLL.data(), ID_POLL.size(), out) == Ea1::Reply::NONE && out.len == 0);
    build_frame(ping, 0x04, 0x00, CMD_PING, 0x13, 0x01, nullptr, 0);
    CHECK(ea1.reply(ping.data, ping.len, out) == Ea1::Reply::NONE);
  }

  if (failures == 0)
    printf("  all passed\n");
  return failures == 0 ? 0 : 1;
}
