#pragma once

#include <utility>
#include <vector>

#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"
#include "../codec.h"
#include "../vitotronic.h"

namespace esphome::vitotronic {

enum class TextType : uint8_t { RAW, ENUM };

// RAW: the whole block as hex bytes. ENUM: a field mapped to text via the `map:` in the YAML.
class VitotronicTextSensor final : public Component, public text_sensor::TextSensor, public Datapoint {
 public:
  void dump_config() override;

  void set_text_type(TextType type) { this->text_type_ = type; }
  void set_field(FieldSpec field) { this->field_ = field; }
  void add_option(int32_t value, const char *text) { this->options_.emplace_back(value, text); }

  void on_data(const uint8_t *data, uint8_t len) override;

 protected:
  TextType text_type_{TextType::RAW};
  FieldSpec field_;
  std::vector<std::pair<int32_t, const char *>> options_;
};

}  // namespace esphome::vitotronic
