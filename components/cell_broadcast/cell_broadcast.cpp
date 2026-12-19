#include "cell_broadcast.h"
#include "esphome/core/log.h"

namespace esphome::cell_broadcast {

static const char *const TAG = "cell_broadcast";

void CellBroadcast::dump_config() { ESP_LOGCONFIG(TAG, "Cell broadcast:\n  Channels: %s", this->channels_); }

}  // namespace esphome::cell_broadcast
