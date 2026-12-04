#include "m5stack_8encoder.h"
#include "esphome/core/log.h"

#include <algorithm>

namespace esphome::m5stack_8encoder {

static const char *const TAG = "m5stack_8encoder";

// registers (8Encoder I2C Protocol V2 + M5Unit-8Encoder-Internal-FW): the firmware answers a 1-byte write with
// that register (a counter read returns only its 4 bytes), write and read are separate transactions
static const uint8_t REG_COUNTER = 0x00;  // 8x int32 LE
static const uint8_t REG_RESET = 0x40;    // + i, write 1
static const uint8_t REG_SWITCH = 0x60;   // 0 / 1
static const uint8_t REG_CHANGED = 0x61;  // bit i = counter i changed, cleared by the read
static const uint8_t REG_BUTTONS = 0x62;  // bit i = button i, 0 = pressed
static const uint8_t REG_RGB = 0x70;      // 9x R, G, B
static const uint8_t REG_VERSION = 0xFE;
// counter steps per encoder detent (firmware V3)
static const int64_t COUNTS_PER_DETENT = 2;

i2c::ErrorCode Unit8Encoder::read_reg_(uint8_t reg, uint8_t *data, size_t len) {
  i2c::ErrorCode err = this->write(&reg, 1);
  return err != i2c::ERROR_OK ? err : this->read(data, len);
}

void Unit8Encoder::setup() {
  if (this->read_reg_(REG_VERSION, &this->version_, 1) != i2c::ERROR_OK) {
    this->mark_failed();
    return;
  }
  // V1 has no change flags (0x61) or button byte (0x62): nothing would ever be read
  if (this->version_ < 2) {
    ESP_LOGE(TAG, "Firmware V%u, needs V2+ (M5Unit-8Encoder-Internal-FW, flashed over SWD)", this->version_);
    this->mark_failed();
  }
}

void Unit8Encoder::update() {
  bool ok = true;
  uint8_t changed;
  if (this->read_reg_(REG_CHANGED, &changed, 1) == i2c::ERROR_OK) {
    this->pending_ |= changed;
  } else {
    ok = false;
  }
  for (uint8_t i = 0; i < 8; i++) {
    if (!(this->pending_ >> i & 1))
      continue;
    uint8_t d[4];
    if (this->encoders_[i] != nullptr) {
      if (this->read_reg_(REG_COUNTER + i * 4, d, 4) != i2c::ERROR_OK) {
        ok = false;
        continue;  // stays pending
      }
      // the unit counts 2 per detent; min/max and the published value are detents
      int64_t v = (int32_t) (d[0] | d[1] << 8 | d[2] << 16 | (uint32_t) d[3] << 24);
      int64_t lo = std::max<int64_t>(INT32_MIN, (int64_t) this->min_[i] * COUNTS_PER_DETENT);
      int64_t hi = std::min<int64_t>(INT32_MAX, (int64_t) this->max_[i] * COUNTS_PER_DETENT);
      int64_t c = v < lo ? lo : (v > hi ? hi : v);
      if (c != v) {
        // held at the end: the counter itself is set back, so turning back moves at once
        uint8_t w[4] = {(uint8_t) c, (uint8_t) (c >> 8), (uint8_t) (c >> 16), (uint8_t) (c >> 24)};
        if (this->write_register(REG_COUNTER + i * 4, w, 4) != i2c::ERROR_OK) {
          ok = false;
          continue;  // stays pending
        }
      }
      this->encoders_[i]->publish_state((int32_t) (c >= 0 ? c / COUNTS_PER_DETENT : -((-c + 1) / COUNTS_PER_DETENT)));
    }
    this->pending_ &= ~(1 << i);
  }
  uint8_t b;
  if (this->read_reg_(REG_BUTTONS, &b, 1) == i2c::ERROR_OK) {
    for (uint8_t i = 0; i < 8; i++) {
      if (this->buttons_[i] != nullptr)
        this->buttons_[i]->publish_state(!(b >> i & 1));
    }
  } else {
    ok = false;
  }
  if (this->switch_ != nullptr) {
    if (this->read_reg_(REG_SWITCH, &b, 1) == i2c::ERROR_OK) {
      this->switch_->publish_state(b != 0);
    } else {
      ok = false;
    }
  }
  if (ok) {
    this->status_clear_warning();
  } else {
    this->status_set_warning();
  }
}

bool Unit8Encoder::set_leds(const uint8_t *rgb, uint8_t count) {
  return this->write_register(REG_RGB, rgb, (count > 9 ? 9 : count) * 3) == i2c::ERROR_OK;
}

bool Unit8Encoder::reset_counter(uint8_t i) {
  uint8_t one = 1;
  if (i > 7 || this->write_register(REG_RESET + i, &one, 1) != i2c::ERROR_OK)
    return false;
  this->pending_ |= 1 << i;
  return true;
}

void Unit8Encoder::dump_config() {
  ESP_LOGCONFIG(TAG, "Unit 8Encoder:\n  Firmware: %u", this->version_);
  LOG_I2C_DEVICE(this);
  LOG_UPDATE_INTERVAL(this);
  for (auto *s : this->encoders_)
    LOG_SENSOR("  ", "Encoder", s);
  for (auto *b : this->buttons_)
    LOG_BINARY_SENSOR("  ", "Button", b);
  LOG_BINARY_SENSOR("  ", "Switch", this->switch_);
}

}  // namespace esphome::m5stack_8encoder
