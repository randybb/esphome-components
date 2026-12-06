#pragma once

#include "esphome/components/i2c/i2c.h"
#include "esphome/components/motion/motion_component.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

namespace esphome::icm20600 {

// Full-scale ranges: FS_SEL bits [4:3] of ACCEL_CONFIG / GYRO_CONFIG
enum ICM20600AccelRange : uint8_t {
  ICM20600_ACCEL_RANGE_2G = 0,
  ICM20600_ACCEL_RANGE_4G = 1,
  ICM20600_ACCEL_RANGE_8G = 2,
  ICM20600_ACCEL_RANGE_16G = 3,
};

enum ICM20600GyroRange : uint8_t {
  ICM20600_GYRO_RANGE_250 = 0,
  ICM20600_GYRO_RANGE_500 = 1,
  ICM20600_GYRO_RANGE_1000 = 2,
  ICM20600_GYRO_RANGE_2000 = 3,
};

/// TDK InvenSense ICM-20600 6-axis IMU on I2C (e.g. the Seeed Grove IMU 9DOF, with an AK09918 beside it)
class ICM20600Component final : public motion::MotionComponent, public i2c::I2CDevice {
 public:
  void setup() override;
  void dump_config() override;

  void set_accel_range(ICM20600AccelRange range) { this->accel_range_ = range; }
  void set_gyro_range(ICM20600GyroRange range) { this->gyro_range_ = range; }

  template<typename F> void add_temperature_listener(F &&callback) {
    this->temperature_callback_.add(std::forward<F>(callback));
  }

 protected:
  bool update_data(motion::MotionData &data) override;

  ICM20600AccelRange accel_range_{ICM20600_ACCEL_RANGE_2G};
  ICM20600GyroRange gyro_range_{ICM20600_GYRO_RANGE_250};
  LazyCallbackManager<void(float)> temperature_callback_{};
};

}  // namespace esphome::icm20600
