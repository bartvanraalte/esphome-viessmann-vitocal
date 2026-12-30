#pragma once

// Weekly programmes (switching times) of the Vitotronic 200 WO1C, e.g. 0x92E0 for DHW. Pure C++
// without ESPHome dependencies, so the host tests (tests/vitotronic/codec_test.cpp) can check it.
//
// Each day is its own 24-byte block at base + 8 * day (day 0 = Monday): 8 windows of
// (start, end, level). A time byte is hour * 8 + minutes / 10, so 0xC0 is 24:00. Unused windows
// have start = end = 0; their level byte differs per programme (HC1 fills them with 1), so a
// rewrite keeps whatever filler the controller already uses. Windows may overlap (the DHW
// programme has an all-day Standard window under its setpoint-2 windows) and keep their order.

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace esphome::vitotronic {

static constexpr uint8_t SCHEDULE_DAYS = 7;
static constexpr uint8_t SCHEDULE_WINDOWS = 8;
static constexpr uint8_t SCHEDULE_BLOCK = SCHEDULE_WINDOWS * 3;
static constexpr const char *const SCHEDULE_DAY_NAMES[SCHEDULE_DAYS] = {"Mon", "Tue", "Wed", "Thu",
                                                                        "Fri", "Sat", "Sun"};

struct TimeWindow {
  uint16_t start;  // minutes since midnight
  uint16_t end;
  uint8_t level;
};

inline uint16_t schedule_decode_time(uint8_t b) { return (b >> 3) * 60 + (b & 7) * 10; }
inline uint8_t schedule_encode_time(uint16_t minutes) { return (minutes / 60) << 3 | (minutes % 60) / 10; }

// The windows of one day block; only those in use unless `all` is set.
inline std::vector<TimeWindow> schedule_decode(const uint8_t *block, bool all = false) {
  std::vector<TimeWindow> out;
  for (uint8_t i = 0; i < SCHEDULE_WINDOWS; i++) {
    TimeWindow w{schedule_decode_time(block[3 * i]), schedule_decode_time(block[3 * i + 1]), block[3 * i + 2]};
    if (all || w.start != 0 || w.end != 0)
      out.push_back(w);
  }
  return out;
}

// Level byte the controller puts in unused windows (that of the first unused one, else 0).
inline uint8_t schedule_filler(const uint8_t *block) {
  for (auto &w : schedule_decode(block, true)) {
    if (w.start == 0 && w.end == 0)
      return w.level;
  }
  return 0;
}

// At most SCHEDULE_WINDOWS windows; the rest of the block is filled with unused windows.
inline void schedule_encode(const std::vector<TimeWindow> &windows, uint8_t filler, uint8_t *block) {
  for (uint8_t i = 0; i < SCHEDULE_WINDOWS; i++) {
    const bool used = i < windows.size();
    block[3 * i] = used ? schedule_encode_time(windows[i].start) : 0;
    block[3 * i + 1] = used ? schedule_encode_time(windows[i].end) : 0;
    block[3 * i + 2] = used ? windows[i].level : filler;
  }
}

// Parses "HH:MM-HH:MM=L, ..." (empty: no windows). `level_ok(level)` tells whether the programme
// has that level. Returns an empty string on success, otherwise what is wrong.
template<typename F> std::string schedule_parse(const std::string &spec, F level_ok, std::vector<TimeWindow> &out) {
  size_t pos = 0;
  while (pos < spec.size()) {
    size_t comma = spec.find(',', pos);
    std::string item = spec.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
    pos = comma == std::string::npos ? spec.size() : comma + 1;
    if (item.find_first_not_of(' ') == std::string::npos)
      continue;
    unsigned h1, m1, h2, m2, level;
    char tail;
    if (sscanf(item.c_str(), " %u:%u - %u:%u = %u %c", &h1, &m1, &h2, &m2, &level, &tail) != 5)
      return "cannot read '" + item + "', expected HH:MM-HH:MM=level";
    if (m1 % 10 || m2 % 10 || m1 > 50 || m2 > 50 || h1 > 23 || h2 > 24 || (h2 == 24 && m2 != 0))
      return "'" + item + "': times are 00:00..24:00 in steps of 10 minutes";
    uint16_t start = h1 * 60 + m1, end = h2 * 60 + m2;
    if (start >= end)
      return "'" + item + "': start must be before end";
    if (level > 255 || !level_ok((uint8_t) level))
      return "'" + item + "': level " + std::to_string(level) + " does not exist for this programme";
    if (out.size() >= SCHEDULE_WINDOWS)
      return "at most 8 windows per day";
    out.push_back(TimeWindow{start, end, (uint8_t) level});
  }
  return "";
}

}  // namespace esphome::vitotronic
