#include "ak09918.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <cmath>
#include <numbers>

namespace esphome::ak09918 {

static const char *const TAG = "ak09918";

// register map (AK09918C datasheet)
static constexpr uint8_t REG_WIA1 = 0x00;  // 0x48 (AKM), WIA2 0x0C (AK09918)
static constexpr uint8_t REG_ST1 = 0x10;   // ST1, HXL..HZH (int16 LE), TMPS, ST2: 9 bytes
static constexpr uint8_t REG_CNTL2 = 0x31;
static constexpr uint8_t REG_CNTL3 = 0x32;
static constexpr uint8_t ST1_DRDY = 0x01;
static constexpr uint8_t ST2_HOFL = 0x08;
static constexpr uint8_t CNTL2_CONTINUOUS_100HZ = 0x08;
static constexpr uint8_t CNTL3_SRST = 0x01;
static constexpr float UT_PER_LSB = 0.15f;

void AK09918Component::setup() {
  uint8_t wia[2];
  if (!this->setup_check(this->read_register(REG_WIA1, wia, 2) == i2c::ERROR_OK,
                         LOG_STR("No response, check wiring")))
    return;
  if (wia[0] != 0x48 || wia[1] != 0x0C) {
    ESP_LOGE(TAG, "Unexpected device ID 0x%02X 0x%02X (expected 0x48 0x0C)", wia[0], wia[1]);
    this->mark_failed(LOG_STR("Wrong chip ID"));
    return;
  }
  // a mode change needs power-down first; the soft reset ends in power-down
  if (!this->setup_check(this->write_byte(REG_CNTL3, CNTL3_SRST), LOG_STR("Reset failed")))
    return;
  delay(1);  // NOLINT
  this->setup_check(this->write_byte(REG_CNTL2, CNTL2_CONTINUOUS_100HZ), LOG_STR("Mode setting failed"));
}

void AK09918Component::dump_config() {
  ESP_LOGCONFIG(TAG, "AK09918:");
  LOG_I2C_DEVICE(this);
  LOG_UPDATE_INTERVAL(this);
  LOG_SENSOR("  ", "X Axis", this->x_sensor_);
  LOG_SENSOR("  ", "Y Axis", this->y_sensor_);
  LOG_SENSOR("  ", "Z Axis", this->z_sensor_);
  LOG_SENSOR("  ", "Heading", this->heading_sensor_);
}

void AK09918Component::update() {
  // one burst from ST1 to ST2: reading ST2 releases the data registers for the next sample
  uint8_t d[9];
  if (this->read_register(REG_ST1, d, sizeof(d)) != i2c::ERROR_OK) {
    this->status_set_warning();
    return;
  }
  this->status_clear_warning();
  if (!(d[0] & ST1_DRDY))
    return;  // no new sample since the last read
  if (d[8] & ST2_HOFL) {
    ESP_LOGW(TAG, "Magnetic sensor overflow");
    return;
  }
  const float x = (int16_t) (d[1] | d[2] << 8) * UT_PER_LSB;
  const float y = (int16_t) (d[3] | d[4] << 8) * UT_PER_LSB;
  const float z = (int16_t) (d[5] | d[6] << 8) * UT_PER_LSB;
  // the same convention as hmc5883l
  const float heading = atan2f(0.0f - x, y) * 180.0f / std::numbers::pi_v<float>;
  ESP_LOGV(TAG, "x=%.2fµT y=%.2fµT z=%.2fµT heading=%.1f°", x, y, z, heading);
  if (this->x_sensor_ != nullptr)
    this->x_sensor_->publish_state(x);
  if (this->y_sensor_ != nullptr)
    this->y_sensor_->publish_state(y);
  if (this->z_sensor_ != nullptr)
    this->z_sensor_->publish_state(z);
  if (this->heading_sensor_ != nullptr)
    this->heading_sensor_->publish_state(heading);
}

}  // namespace esphome::ak09918
