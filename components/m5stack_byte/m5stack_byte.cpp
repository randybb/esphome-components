#include "m5stack_byte.h"
#include "esphome/core/log.h"

namespace esphome::m5stack_byte {

static const char *const TAG = "m5stack_byte";

// registers (M5Unit-ByteButton library + M5Unit-ByteButton-Internal-FW): the firmware answers a 1-byte write with
// that register, so write and read are separate transactions
static const uint8_t REG_STATUS = 0x00;     // bit i = input i, raw pin level
static const uint8_t REG_LED_MODE = 0x19;   // 0 user-defined (RGB registers), 1 system (on/off colours by state)
static const uint8_t REG_RGB888 = 0x20;     // 9x uint32 LE 0x00RRGGBB
static const uint8_t REG_VERSION = 0xFE;

void UnitByte::setup() {
  uint8_t reg = REG_VERSION;
  if (this->write(&reg, 1) != i2c::ERROR_OK || this->read(&this->version_, 1) != i2c::ERROR_OK) {
    this->mark_failed();
    return;
  }
}

void UnitByte::update() {
  uint8_t reg = REG_STATUS;
  if (this->write(&reg, 1) != i2c::ERROR_OK || this->read(&this->state_, 1) != i2c::ERROR_OK) {
    this->status_set_warning();
    return;
  }
  this->status_clear_warning();
  for (uint8_t i = 0; i < 8; i++) {
    if (this->buttons_[i] != nullptr)
      this->buttons_[i]->publish_state(this->state_ >> i & 1);
  }
}

bool UnitByte::set_leds(const uint8_t *rgb, uint8_t count) {
  if (count > 9)
    count = 9;
  if (!this->user_leds_) {
    uint8_t mode = 0;
    if (this->write_register(REG_LED_MODE, &mode, 1) != i2c::ERROR_OK)
      return false;
    this->user_leds_ = true;
  }
  uint8_t d[36];
  for (uint8_t i = 0; i < count; i++) {
    d[i * 4] = rgb[i * 3 + 2];
    d[i * 4 + 1] = rgb[i * 3 + 1];
    d[i * 4 + 2] = rgb[i * 3];
    d[i * 4 + 3] = 0;
  }
  return this->write_register(REG_RGB888, d, count * 4) == i2c::ERROR_OK;
}

void UnitByte::dump_config() {
  ESP_LOGCONFIG(TAG, "Unit Byte:\n  Firmware: %u", this->version_);
  LOG_I2C_DEVICE(this);
  LOG_UPDATE_INTERVAL(this);
  for (auto *b : this->buttons_)
    LOG_BINARY_SENSOR("  ", "Input", b);
}

}  // namespace esphome::m5stack_byte
