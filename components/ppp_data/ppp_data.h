#pragma once
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"

namespace esphome::ppp_data {

// Bytes of the IP packets in and out over the modem's PPP link since boot
class PPPData : public PollingComponent {
  SUB_SENSOR(total)
  SUB_SENSOR(received)
  SUB_SENSOR(sent)

 public:
  void setup() override;
  void update() override;
  void dump_config() override;
};

}  // namespace esphome::ppp_data
