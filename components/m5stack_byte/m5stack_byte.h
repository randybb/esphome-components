#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/i2c/i2c.h"
#include "esphome/core/component.h"

namespace esphome::m5stack_byte {

/// M5Stack Unit ByteButton / ByteSwitch (STM32G031): 8 inputs, 9 WS2812 (0-7 at the inputs, 8 the status LED)
class UnitByte : public PollingComponent, public i2c::I2CDevice {
 public:
  void set_button(uint8_t i, binary_sensor::BinarySensor *s) { this->buttons_[i] = s; }
  void setup() override;
  void update() override;
  void dump_config() override;
  /// LEDs 0..count-1 from R, G, B triplets; the first call switches the unit to user-defined LEDs
  bool set_leds(const uint8_t *rgb, uint8_t count);
  /// raw input bits, bit i = input i (the pin level, as the unit reports it)
  uint8_t get_state() const { return this->state_; }

 protected:
  binary_sensor::BinarySensor *buttons_[8]{};
  uint8_t version_{0};
  uint8_t state_{0};
  bool user_leds_{false};
};

}  // namespace esphome::m5stack_byte
