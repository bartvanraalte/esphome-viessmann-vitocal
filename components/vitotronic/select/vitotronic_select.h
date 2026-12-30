#pragma once

#include <vector>

#include "esphome/components/select/select.h"
#include "esphome/core/component.h"
#include "../codec.h"
#include "../vitotronic.h"

namespace esphome::vitotronic {

// A setting with a list of values; only the listed raw values can ever be written.
class VitotronicSelect final : public Component, public select::Select, public Datapoint {
 public:
  void dump_config() override;

  void set_hub(Vitotronic *hub) { this->hub_ = hub; }
  void set_field(FieldSpec field) { this->field_ = field; }
  // Raw value per option, in the same order as the select's options.
  void set_values(std::vector<int32_t> values) { this->values_ = std::move(values); }

  void on_data(const uint8_t *data, uint8_t len) override;
  void on_write_done(bool ok) override;

 protected:
  void control(size_t index) override;
  // Shows the controller's value again after a refused or failed write.
  void restore_();

  Vitotronic *hub_{nullptr};
  FieldSpec field_;
  std::vector<int32_t> values_;
};

}  // namespace esphome::vitotronic
