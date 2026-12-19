#include "ppp_data.h"
#include "esphome/core/log.h"

#include <esp_netif.h>
#include <esp_netif_net_stack.h>
#include <lwip/netif.h>
#include <lwip/pbuf.h>

namespace esphome::ppp_data {

static const char *const TAG = "ppp_data";
static constexpr uint32_t HOOK_INTERVAL_MS = 5000;

// Written only in the lwIP thread
static uint64_t s_received = 0;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
static uint64_t s_sent = 0;      // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

static netif_output_fn s_output = nullptr;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
static err_t count_output(struct netif *netif, struct pbuf *p, const ip4_addr_t *dest) {
  s_sent += p->tot_len;
  return s_output(netif, p, dest);
}

#if LWIP_IPV6
static netif_output_ip6_fn s_output_ip6 = nullptr;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)
static err_t count_output_ip6(struct netif *netif, struct pbuf *p, const ip6_addr_t *dest) {
  s_sent += p->tot_len;
  return s_output_ip6(netif, p, dest);
}
#endif

// Wraps the output of the PPP netif once it exists, and again after the link was set up anew
static void hook() {
  esp_netif_t *esp_netif = esp_netif_get_handle_from_ifkey("PPP_DEF");
  auto *netif = esp_netif != nullptr ? static_cast<struct netif *>(esp_netif_get_netif_impl(esp_netif)) : nullptr;
  if (netif == nullptr)
    return;
  if (netif->output != nullptr && netif->output != count_output) {
    s_output = netif->output;
    netif->output = count_output;
  }
#if LWIP_IPV6
  if (netif->output_ip6 != nullptr && netif->output_ip6 != count_output_ip6) {
    s_output_ip6 = netif->output_ip6;
    netif->output_ip6 = count_output_ip6;
  }
#endif
}

void PPPData::setup() { this->set_interval(HOOK_INTERVAL_MS, hook); }

void PPPData::update() {
  if (this->total_sensor_ != nullptr)
    this->total_sensor_->publish_state((s_received + s_sent) / 1000.0f);
  if (this->received_sensor_ != nullptr)
    this->received_sensor_->publish_state(s_received / 1000.0f);
  if (this->sent_sensor_ != nullptr)
    this->sent_sensor_->publish_state(s_sent / 1000.0f);
}

void PPPData::dump_config() {
  ESP_LOGCONFIG(TAG, "PPP data:");
  LOG_UPDATE_INTERVAL(this);
  LOG_SENSOR("  ", "Total", this->total_sensor_);
  LOG_SENSOR("  ", "Received", this->received_sensor_);
  LOG_SENSOR("  ", "Sent", this->sent_sensor_);
}

}  // namespace esphome::ppp_data

// -Wl,--wrap=ppp_input, see sensor.py
extern "C" {
void __real_ppp_input(void *pcb, struct pbuf *p);  // NOLINT
void __wrap_ppp_input(void *pcb, struct pbuf *p) {  // NOLINT
  esphome::ppp_data::s_received += p->tot_len;
  __real_ppp_input(pcb, p);
}
}
