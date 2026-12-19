#pragma once
#include "decoder.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/hal.h"

namespace esphome::cell_broadcast {

// Cell broadcast messages (EU-Alert, CMAS / WEA, ...) from the +CBM URCs of a modem: feed them to add(),
// on_message fires once per complete message. The modem itself is set up by the config (AT+CSCB, AT+CNMI).
class CellBroadcast : public Component {
 public:
  explicit CellBroadcast(uint32_t page_timeout_ms) : receiver_(page_timeout_ms) {}
  void setup() override {
    // A message whose pages stopped coming goes out with " [...] " in their place
    this->set_interval(1000, [this]() {
      Message m;
      while (this->receiver_.flush(millis(), m))
        this->message_trigger_.trigger(m);
    });
  }
  void dump_config() override;

  // A +CBM URC with its PDU line, or the PDU line alone
  void add(const std::string &urc) {
    Message m;
    if (this->receiver_.add(urc, millis(), m))
      this->message_trigger_.trigger(m);
  }
  void set_channels(const char *channels) { this->channels_ = channels; }
  // The configured channels for AT+CSCB, e.g. "4370-4395,919"
  const char *get_channels() const { return this->channels_; }
  Trigger<Message> *get_message_trigger() { return &this->message_trigger_; }

 protected:
  Receiver receiver_;
  const char *channels_{""};
  Trigger<Message> message_trigger_;
};

}  // namespace esphome::cell_broadcast
