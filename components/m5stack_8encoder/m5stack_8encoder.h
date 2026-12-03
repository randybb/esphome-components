#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/i2c/i2c.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"

namespace esphome::m5stack_8encoder {

/// M5Stack Unit 8Encoder (STM32F030, I2C 0x41): 8 encoders with push buttons, a toggle switch, 9 WS2812
class Unit8Encoder : public PollingComponent, public i2c::I2CDevice {
 public:
  void set_encoder(uint8_t i, sensor::Sensor *s) { this->encoders_[i] = s; }
  void set_button(uint8_t i, binary_sensor::BinarySensor *s) { this->buttons_[i] = s; }
  /// holds the unit's counter i in min..max (also at runtime, e.g. switching between a position and free turning)
  void set_range(uint8_t i, int32_t min, int32_t max) {
    this->min_[i] = min;
    this->max_[i] = max;
    this->pending_ |= 1 << i;  // read (and clamp) it again
  }
  void set_switch(binary_sensor::BinarySensor *s) { this->switch_ = s; }
  void setup() override;
  void update() override;
  void dump_config() override;
  /// LEDs 0..count-1 (0-7 at the encoders, 8 at the switch) from R, G, B triplets
  bool set_leds(const uint8_t *rgb, uint8_t count);
  /// zeroes the counter of encoder i
  bool reset_counter(uint8_t i);

 protected:
  i2c::ErrorCode read_reg_(uint8_t reg, uint8_t *data, size_t len);
  sensor::Sensor *encoders_[8]{};
  binary_sensor::BinarySensor *buttons_[8]{};
  binary_sensor::BinarySensor *switch_{nullptr};
  int32_t min_[8]{INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN};
  int32_t max_[8]{INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX};
  uint8_t version_{0};
  uint8_t pending_{0xFF};  // counters to read: all at start, then the unit's change flags
};

}  // namespace esphome::m5stack_8encoder
