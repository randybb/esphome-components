#include "picocalc_keyboard.h"
#include "esphome/core/log.h"

namespace esphome::picocalc_keyboard {

static const char *const TAG = "picocalc_keyboard";

static constexpr uint8_t SOF = 0xA5;
// device -> host
static constexpr uint8_t T_KEY_EVENT = 0x01;  // [state, key]
static constexpr uint8_t T_REG_RESPONSE = 0x04;  // [reg, data...]
// host -> device
static constexpr uint8_t T_REG_READ = 0x10;  // [reg]
static constexpr uint8_t T_REG_WRITE = 0x11;  // [reg, data...]
static constexpr uint8_t T_PING = 0x12;  // device answers with BOOT

static constexpr uint8_t KEY_PRESSED = 1;  // 2 = hold, 3 = released
static constexpr uint8_t KEY_MOD_FIRST = 0xA1;  // Alt, Shift L/R, Sym, Ctrl: the BIOS already applies them
static constexpr uint8_t KEY_MOD_LAST = 0xA5;

static uint8_t crc8(uint8_t crc, uint8_t byte) {
  crc ^= byte;
  for (int i = 0; i < 8; i++)
    crc = (crc & 0x80) ? (uint8_t) ((crc << 1) ^ 0x07) : (uint8_t) (crc << 1);
  return crc;
}

void PicoCalcKeyboard::setup() { this->send_frame_(T_PING, nullptr, 0); }

void PicoCalcKeyboard::loop() {
  uint8_t byte;
  while (this->available() && this->read_byte(&byte)) {
    switch (this->rx_state_) {
      case RxState::SOF:
        if (byte == SOF)
          this->rx_state_ = RxState::TYPE;
        break;
      case RxState::TYPE:
        this->rx_type_ = byte;
        this->rx_state_ = RxState::LEN;
        break;
      case RxState::LEN:
        if (byte > sizeof(this->rx_payload_)) {
          this->rx_state_ = RxState::SOF;
          break;
        }
        this->rx_len_ = byte;
        this->rx_index_ = 0;
        this->rx_state_ = byte ? RxState::PAYLOAD : RxState::CRC;
        break;
      case RxState::PAYLOAD:
        this->rx_payload_[this->rx_index_++] = byte;
        if (this->rx_index_ >= this->rx_len_)
          this->rx_state_ = RxState::CRC;
        break;
      case RxState::CRC: {
        uint8_t crc = crc8(crc8(0, this->rx_type_), this->rx_len_);
        for (uint8_t i = 0; i < this->rx_len_; i++)
          crc = crc8(crc, this->rx_payload_[i]);
        if (crc == byte) {
          this->handle_frame_();
        } else {
          ESP_LOGW(TAG, "Bad CRC on frame type 0x%02X", this->rx_type_);
        }
        this->rx_state_ = RxState::SOF;
        break;
      }
    }
  }
}

void PicoCalcKeyboard::handle_frame_() {
  const uint8_t *p = this->rx_payload_;
  if (this->rx_type_ == T_KEY_EVENT && this->rx_len_ >= 2) {
    ESP_LOGV(TAG, "Key 0x%02X state %u", p[1], p[0]);
    if (p[0] == KEY_PRESSED && (p[1] < KEY_MOD_FIRST || p[1] > KEY_MOD_LAST))
      this->send_key_(p[1]);
  } else if (this->rx_type_ == T_REG_RESPONSE && this->rx_len_ >= 2) {
    if (p[0] == REG_BAT && this->battery_sensor_ != nullptr)
      this->battery_sensor_->publish_state(p[1] & 0x7F);
  }
}

void PicoCalcKeyboard::update() {
  if (this->battery_sensor_ != nullptr) {
    uint8_t reg = REG_BAT;
    this->send_frame_(T_REG_READ, &reg, 1);
  }
}

void PicoCalcKeyboard::write_register(uint8_t reg, uint8_t value) {
  uint8_t payload[2] = {reg, value};
  this->send_frame_(T_REG_WRITE, payload, 2);
}

void PicoCalcKeyboard::send_frame_(uint8_t type, const uint8_t *payload, uint8_t len) {
  uint8_t frame[3 + 16 + 1] = {SOF, type, len};
  uint8_t crc = crc8(crc8(0, type), len);
  for (uint8_t i = 0; i < len; i++) {
    frame[3 + i] = payload[i];
    crc = crc8(crc, payload[i]);
  }
  frame[3 + len] = crc;
  this->write_array(frame, 4 + len);
}

void PicoCalcKeyboard::dump_config() {
  ESP_LOGCONFIG(TAG, "PicoCalc keyboard (UART BIOS):");
  LOG_UPDATE_INTERVAL(this);
  LOG_SENSOR("  ", "Battery level", this->battery_sensor_);
}

}  // namespace esphome::picocalc_keyboard
