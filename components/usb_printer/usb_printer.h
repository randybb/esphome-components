#pragma once

#if defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || defined(USE_ESP32_VARIANT_ESP32S3)
#include "esphome/components/socket/socket.h"
#include "esphome/components/usb_host/usb_host.h"

#include <atomic>
#include <memory>

namespace esphome::usb_printer {

/// Raw TCP print server (JetDirect, port 9100) for a USB printer class device: bytes from the
/// TCP client go to the printer's bulk OUT endpoint, bytes from its bulk IN endpoint (status,
/// e.g. Brother QL) go back to the client. One client at a time, accepted only while the
/// printer is connected.
class USBPrinter : public usb_host::USBClient {
 public:
  using usb_host::USBClient::USBClient;

  void set_port(uint16_t port) { this->port_ = port; }

  void loop() override;
  void dump_config() override;
  void on_shutdown() override;

 protected:
  void on_connected() override;
  void on_disconnected() override;

  void poll_listen_();
  void close_client_();
  void read_client_();
  void start_in_();
  void forward_in_();

  // Transfer callbacks run in the USB task: they only touch the atomics below and in_data_
  std::atomic<uint8_t> out_inflight_{0};
  std::atomic<bool> out_failed_{false};
  std::atomic<bool> in_started_{false};
  std::atomic<uint8_t> in_len_{0};  // bytes waiting in in_data_, set by the USB task, cleared by loop()
  uint8_t in_data_[usb_host::USB_MAX_PACKET_SIZE]{};

  std::unique_ptr<socket::Socket> listen_;
  std::unique_ptr<socket::Socket> client_;
  // Full speed loop while a job streams, the idle loop interval would cap it at a few kB/s
  HighFrequencyLoopRequester high_freq_;
  const usb_ep_desc_t *out_ep_{nullptr};
  const usb_ep_desc_t *in_ep_{nullptr};
  uint32_t listen_attempt_ms_{0};
  uint32_t bytes_out_{0};
  uint16_t port_{9100};
  uint8_t interface_{0xFF};
};

}  // namespace esphome::usb_printer
#endif
