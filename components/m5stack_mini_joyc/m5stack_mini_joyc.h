#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/i2c/i2c.h"
#include "esphome/components/light/light_output.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"

namespace esphome::m5stack_mini_joyc {

/// M5Stack Hat Mini JoyC (STM32F030, I2C 0x54): calibrated X/Y, button, one SK6812
class MiniJoyC : public PollingComponent, public i2c::I2CDevice {
 public:
  void set_x(sensor::Sensor *s) { this->x_ = s; }
  void set_y(sensor::Sensor *s) { this->y_ = s; }
  void set_button(binary_sensor::BinarySensor *s) { this->button_ = s; }
  void setup() override;
  void update() override;
  void dump_config() override;
  void set_led(uint8_t r, uint8_t g, uint8_t b);

 protected:
  i2c::ErrorCode read_reg_(uint8_t reg, uint8_t *data, size_t len);
  bool read_axis_(uint8_t reg, sensor::Sensor *s);
  sensor::Sensor *x_{nullptr};
  sensor::Sensor *y_{nullptr};
  binary_sensor::BinarySensor *button_{nullptr};
  uint8_t version_{0};
  uint8_t next_{0};  // register read in the next update
};

class MiniJoyCLight : public light::LightOutput {
 public:
  void set_parent(MiniJoyC *parent) { this->parent_ = parent; }
  light::LightTraits get_traits() override {
    light::LightTraits traits;
    traits.set_supported_color_modes({light::ColorMode::RGB});
    return traits;
  }
  void write_state(light::LightState *state) override {
    float r, g, b;
    state->current_values_as_rgb(&r, &g, &b);
    this->parent_->set_led(r * 255, g * 255, b * 255);
  }

 protected:
  MiniJoyC *parent_{nullptr};
};

}  // namespace esphome::m5stack_mini_joyc
