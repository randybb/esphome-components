#pragma once

#include "esphome/components/key_provider/key_provider.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"

namespace esphome::picocalc_keyboard {

// PicoCalc STM32 southbridge, jcs BIOS built with UART_PICO_INTERFACE (the Kefyros BIOS), 115200 8N1.
// Frame: 0xA5 | TYPE | LEN (0..16) | PAYLOAD | CRC8 (poly 0x07, init 0, over TYPE + LEN + PAYLOAD).
static constexpr uint8_t REG_BKL = 0x05;  // LCD backlight step, 0-9
static constexpr uint8_t REG_BK2 = 0x0A;  // keyboard backlight step, 0-3
static constexpr uint8_t REG_BAT = 0x0B;  // battery: bits 0-6 percent, bit 7 charging

class PicoCalcKeyboard : public PollingComponent, public uart::UARTDevice, public key_provider::KeyProvider {
 public:
  void setup() override;
  void loop() override;
  void update() override;  // asks for the battery level
  void dump_config() override;

  void set_battery_sensor(sensor::Sensor *sensor) { this->battery_sensor_ = sensor; }
  /// Fire and forget, e.g. write_register(REG_BKL, 5)
  void write_register(uint8_t reg, uint8_t value);

 protected:
  void send_frame_(uint8_t type, const uint8_t *payload, uint8_t len);
  void handle_frame_();

  enum class RxState : uint8_t { SOF, TYPE, LEN, PAYLOAD, CRC } rx_state_{RxState::SOF};
  uint8_t rx_type_{0};
  uint8_t rx_len_{0};
  uint8_t rx_index_{0};
  uint8_t rx_payload_[16]{};
  sensor::Sensor *battery_sensor_{nullptr};
};

}  // namespace esphome::picocalc_keyboard
