#pragma once
#include "decoder.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/hal.h"

namespace esphome::sms {

// Received SMS from the +CMT URCs of a modem in PDU mode: feed them to add(), on_sms fires once per SMS, its
// parts joined. The modem itself is set up by the config (AT+CMGF=0, AT+CNMI).
class SmsComponent : public Component {
 public:
  explicit SmsComponent(uint32_t part_timeout_ms) : receiver_(part_timeout_ms) {}
  void setup() override {
    // An SMS whose parts stopped coming goes out with " [...] " in their place
    this->set_interval(1000, [this]() {
      Sms sms;
      while (this->receiver_.flush(millis(), sms))
        this->sms_trigger_.trigger(sms);
    });
  }
  void dump_config() override;

  // A +CMT URC with its PDU line, or the PDU line alone
  void add(const std::string &urc) {
    Sms sms;
    if (this->receiver_.add(urc, millis(), sms))
      this->sms_trigger_.trigger(sms);
  }
  Trigger<Sms> *get_sms_trigger() { return &this->sms_trigger_; }

 protected:
  Receiver receiver_;
  Trigger<Sms> sms_trigger_;
};

}  // namespace esphome::sms
