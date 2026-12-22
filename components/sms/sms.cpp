#include "sms.h"
#include "esphome/core/log.h"

namespace esphome::sms {

static const char *const TAG = "sms";

void SmsComponent::dump_config() { ESP_LOGCONFIG(TAG, "SMS (PDU mode)"); }

}  // namespace esphome::sms
