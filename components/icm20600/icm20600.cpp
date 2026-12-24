#include "icm20600.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::icm20600 {

static const char *const TAG = "icm20600";

// register map (ICM-20600 datasheet, the same layout as the ICM-20689)
static constexpr uint8_t REG_CONFIG = 0x1A;  // DLPF_CFG [2:0]
static constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
static constexpr uint8_t REG_ACCEL_CONFIG2 = 0x1D;  // A_DLPF_CFG [2:0], ACCEL_FCHOICE_B = 0
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;  // accel X/Y/Z, temperature, gyro X/Y/Z: 14 bytes, big endian
static constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
static constexpr uint8_t REG_WHO_AM_I = 0x75;
static constexpr uint8_t WHO_AM_I_ICM20600 = 0x11;
static constexpr uint8_t PWR_DEVICE_RESET = 0x80;
static constexpr uint8_t PWR_CLKSEL_AUTO = 0x01;  // awake, best available clock (PLL when the gyro runs)

void ICM20600Component::setup() {
  MotionComponent::setup();
  // the first access after power-up is a soft reset; the chip comes out of it asleep
  if (!this->setup_check(this->write_byte(REG_PWR_MGMT_1, PWR_DEVICE_RESET), LOG_STR("No response, check wiring and address")))
    return;
  delay(100);  // NOLINT
  uint8_t who_am_i = 0;
  if (!this->setup_check(this->read_byte(REG_WHO_AM_I, &who_am_i), LOG_STR("Failed to read WHO_AM_I")))
    return;
  if (who_am_i != WHO_AM_I_ICM20600) {
    ESP_LOGE(TAG, "Unexpected WHO_AM_I 0x%02X (expected 0x%02X)", who_am_i, WHO_AM_I_ICM20600);
    this->mark_failed(LOG_STR("Wrong chip ID"));
    return;
  }
  if (!this->setup_check(this->write_byte(REG_PWR_MGMT_1, PWR_CLKSEL_AUTO) &&
                             this->write_byte(REG_ACCEL_CONFIG, this->accel_range_ << 3) &&
                             this->write_byte(REG_GYRO_CONFIG, this->gyro_range_ << 3) &&  // FCHOICE_B = 0
                             this->write_byte(REG_CONFIG, this->lpf_) &&
                             this->write_byte(REG_ACCEL_CONFIG2, this->lpf_),
                         LOG_STR("Configuration failed")))
    return;
  delay(50);  // NOLINT  settle after waking up
}

void ICM20600Component::dump_config() {
  ESP_LOGCONFIG(TAG,
                "ICM20600:\n"
                "  Accel range: ±%dg\n"
                "  Gyro range: ±%d°/s\n"
                "  Low pass filter: DLPF_CFG %u",
                2 << this->accel_range_, 250 << this->gyro_range_, this->lpf_);
  LOG_I2C_DEVICE(this);
  MotionComponent::dump_config();
}

bool ICM20600Component::update_data(motion::MotionData &data) {
  if (this->is_failed())
    return false;
  uint8_t raw[14];
  if (this->read_register(REG_ACCEL_XOUT_H, raw, sizeof(raw)) != i2c::ERROR_OK) {
    this->status_set_warning();
    return false;
  }
  this->status_clear_warning();
  const float accel = (2.0f * (1U << this->accel_range_)) / 32768.0f;
  const float gyro = (250.0f * (1U << this->gyro_range_)) / 32768.0f;
  for (uint8_t i = 0; i < 3; i++) {
    data.acceleration[i] = encode_value<int16_t>(&raw[i * 2]) * accel;
    data.angular_rate[i] = encode_value<int16_t>(&raw[8 + i * 2]) * gyro;
  }
  if (!this->temperature_callback_.empty())
    this->temperature_callback_.call(encode_value<int16_t>(&raw[6]) / 326.8f + 25.0f);  // datasheet: raw / 326.8 + 25
  return true;
}

}  // namespace esphome::icm20600
