#pragma once

#include "esphome/components/i2c/i2c.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"

namespace esphome::ak09918 {

/// AKM AK09918 3-axis magnetometer (e.g. on the Seeed Grove IMU 9DOF beside an ICM20600): measures continuously,
/// the loop collects every sample, update() publishes their mean
class AK09918Component : public PollingComponent, public i2c::I2CDevice {
 public:
  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;

  void set_x_sensor(sensor::Sensor *s) { this->x_sensor_ = s; }
  void set_y_sensor(sensor::Sensor *s) { this->y_sensor_ = s; }
  void set_z_sensor(sensor::Sensor *s) { this->z_sensor_ = s; }
  void set_heading_sensor(sensor::Sensor *s) { this->heading_sensor_ = s; }

 protected:
  sensor::Sensor *x_sensor_{nullptr};
  sensor::Sensor *y_sensor_{nullptr};
  sensor::Sensor *z_sensor_{nullptr};
  sensor::Sensor *heading_sensor_{nullptr};
  int64_t sum_[3]{};
  uint16_t count_{0};
};

}  // namespace esphome::ak09918
