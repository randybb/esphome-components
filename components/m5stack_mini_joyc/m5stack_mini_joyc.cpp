#include "m5stack_mini_joyc.h"
#include "esphome/core/log.h"

namespace esphome::m5stack_mini_joyc {

static const char *const TAG = "m5stack_mini_joyc";

// registers (M5Stack HAT MiniJoyC I2C Protocol, firmware V1): one register per read, the firmware answers
// a 1-byte write with that register's value. Write and read are separate transactions, as in the M5 library.
// The firmware debounces the button inside its I2C handler (a busy loop), so it NACKs a register write that comes
// right after the previous read: one register per update, in turn
static const uint8_t REG_POS_X = 0x10;  // int16 LE, -512..511, calibrated, 0 = centre
static const uint8_t REG_POS_Y = 0x12;
static const uint8_t REG_BUTTON = 0x30;  // raw pin, 0 = pressed
static const uint8_t REG_LED = 0x40;     // R, G, B; the firmware takes only a 4-byte write
static const uint8_t REG_VERSION = 0xFE;

i2c::ErrorCode MiniJoyC::read_reg_(uint8_t reg, uint8_t *data, size_t len) {
  i2c::ErrorCode err = this->write(&reg, 1);
  return err != i2c::ERROR_OK ? err : this->read(data, len);
}

void MiniJoyC::setup() {
  if (this->read_reg_(REG_VERSION, &this->version_, 1) != i2c::ERROR_OK) {
    this->mark_failed();
    return;
  }
}

bool MiniJoyC::read_axis_(uint8_t reg, sensor::Sensor *s) {
  uint8_t d[2];
  if (this->read_reg_(reg, d, 2) != i2c::ERROR_OK)
    return false;
  float v = (int16_t) (d[0] | d[1] << 8);
  if (s->get_raw_state() != v)
    s->publish_state(v);
  return true;
}

void MiniJoyC::update() {
  bool ok = true;
  switch (this->next_++ % 3) {
    case 0:
      if (this->x_ != nullptr)
        ok = this->read_axis_(REG_POS_X, this->x_);
      break;
    case 1:
      if (this->y_ != nullptr)
        ok = this->read_axis_(REG_POS_Y, this->y_);
      break;
    default:
      if (this->button_ != nullptr) {
        uint8_t b;
        ok = this->read_reg_(REG_BUTTON, &b, 1) == i2c::ERROR_OK;
        if (ok)
          this->button_->publish_state(b == 0);
      }
  }
  if (ok) {
    this->status_clear_warning();
  } else {
    this->status_set_warning();
  }
}

void MiniJoyC::set_led(uint8_t r, uint8_t g, uint8_t b) {
  uint8_t d[3] = {r, g, b};
  this->write_register(REG_LED, d, 3);
}

void MiniJoyC::dump_config() {
  ESP_LOGCONFIG(TAG, "Mini JoyC:\n  Firmware: %u", this->version_);
  LOG_I2C_DEVICE(this);
  LOG_UPDATE_INTERVAL(this);
  LOG_SENSOR("  ", "X", this->x_);
  LOG_SENSOR("  ", "Y", this->y_);
  LOG_BINARY_SENSOR("  ", "Button", this->button_);
}

}  // namespace esphome::m5stack_mini_joyc
