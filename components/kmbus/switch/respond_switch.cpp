#include "respond_switch.h"

namespace esphome::kmbus {

static const char *const TAG = "kmbus.switch";

void RespondSwitch::dump_config() { LOG_SWITCH("", "KM-BUS respond", this); }
void Ea1RespondSwitch::dump_config() { LOG_SWITCH("", "KM-BUS EA1 respond", this); }

}  // namespace esphome::kmbus
