#include "usb_printer.h"

#if defined(USE_ESP32_VARIANT_ESP32P4) || defined(USE_ESP32_VARIANT_ESP32S2) || defined(USE_ESP32_VARIANT_ESP32S3)
#include "esphome/core/application.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cerrno>
#include <cinttypes>

namespace esphome::usb_printer {

static const char *const TAG = "usb_printer";

static constexpr uint8_t USB_CLASS_PRINTER_ = 0x07;
static constexpr uint32_t LISTEN_RETRY_MS = 5000;
// Bulk OUT transfers in flight; one request stays free for the IN endpoint
static constexpr uint8_t MAX_OUT_INFLIGHT = std::min<size_t>(8, usb_host::MAX_REQUESTS - 1);

static bool is_bulk(const usb_ep_desc_t *ep) {
  return (ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) == USB_BM_ATTRIBUTES_XFER_BULK;
}

void USBPrinter::dump_config() {
  USBClient::dump_config();
  ESP_LOGCONFIG(TAG, "  Raw print port: %u", this->port_);
}

void USBPrinter::on_shutdown() {
  this->close_client_();
  this->listen_.reset();
}

void USBPrinter::on_connected() {
  const usb_config_desc_t *config_desc;
  if (usb_host_get_active_config_descriptor(this->device_handle_, &config_desc) != ESP_OK) {
    ESP_LOGE(TAG, "No configuration descriptor");
    this->disconnect();
    return;
  }
  for (uint8_t i = 0; i != config_desc->bNumInterfaces; i++) {
    int conf_offset = 0;
    const auto *intf = usb_parse_interface_descriptor(config_desc, i, 0, &conf_offset);
    if (intf == nullptr || intf->bInterfaceClass != USB_CLASS_PRINTER_)
      continue;
    const usb_ep_desc_t *out_ep = nullptr;
    const usb_ep_desc_t *in_ep = nullptr;
    for (uint8_t e = 0; e != intf->bNumEndpoints; e++) {
      int ep_offset = conf_offset;
      const auto *ep = usb_parse_endpoint_descriptor_by_index(intf, e, config_desc->wTotalLength, &ep_offset);
      if (ep == nullptr || !is_bulk(ep))
        continue;
      if (ep->bEndpointAddress & usb_host::USB_DIR_IN) {
        in_ep = ep;
      } else {
        out_ep = ep;
      }
    }
    if (out_ep == nullptr)
      continue;
    esp_err_t err = usb_host_interface_claim(this->handle_, this->device_handle_, intf->bInterfaceNumber, 0);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "Claiming interface %u failed: %s", intf->bInterfaceNumber, esp_err_to_name(err));
      break;
    }
    this->interface_ = intf->bInterfaceNumber;
    this->out_ep_ = out_ep;
    this->in_ep_ = in_ep;
    this->out_inflight_.store(0);
    this->out_failed_.store(false);
    this->in_started_.store(false);
    this->in_len_.store(0);
    ESP_LOGI(TAG, "Printer on interface %u (protocol %u), OUT 0x%02X, IN 0x%02X", this->interface_,
             intf->bInterfaceProtocol, out_ep->bEndpointAddress, in_ep != nullptr ? in_ep->bEndpointAddress : 0);
    this->status_clear_error();
    this->start_in_();
    return;
  }
  // Brother QL with the Editor Lite LED on shows up as a mass storage device instead
  this->status_set_error(LOG_STR("No USB printer interface"));
  this->disconnect();
}

void USBPrinter::on_disconnected() {
  this->close_client_();
  for (const auto *ep : {this->out_ep_, this->in_ep_}) {
    if (ep != nullptr) {
      usb_host_endpoint_halt(this->device_handle_, ep->bEndpointAddress);
      usb_host_endpoint_flush(this->device_handle_, ep->bEndpointAddress);
    }
  }
  if (this->interface_ != 0xFF)
    usb_host_interface_release(this->handle_, this->device_handle_, this->interface_);
  this->interface_ = 0xFF;
  this->out_ep_ = nullptr;
  this->in_ep_ = nullptr;
  this->out_inflight_.store(0);
  this->in_started_.store(false);
  this->in_len_.store(0);
  USBClient::on_disconnected();
}

void USBPrinter::poll_listen_() {
  if (this->listen_ != nullptr)
    return;
  uint32_t now = App.get_loop_component_start_time();
  if (this->listen_attempt_ms_ != 0 && now - this->listen_attempt_ms_ < LISTEN_RETRY_MS)
    return;
  this->listen_attempt_ms_ = now | 1;
  auto sock = socket::socket_ip_loop_monitored(SOCK_STREAM, IPPROTO_TCP);
  if (sock == nullptr) {
    ESP_LOGW(TAG, "No socket for port %u: %d", this->port_, errno);
    return;
  }
  int yes = 1;
  sock->setsockopt(SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  struct sockaddr_storage local;
  socklen_t len = socket::set_sockaddr_any(reinterpret_cast<struct sockaddr *>(&local), sizeof(local), this->port_);
  if (sock->setblocking(false) != 0 || len == 0 || sock->bind(reinterpret_cast<struct sockaddr *>(&local), len) != 0 ||
      sock->listen(1) != 0) {
    ESP_LOGW(TAG, "Listen on %u failed: %d", this->port_, errno);
    return;
  }
  ESP_LOGI(TAG, "Listening on %u", this->port_);
  this->listen_ = std::move(sock);
}

void USBPrinter::close_client_() {
  if (this->client_ == nullptr)
    return;
  ESP_LOGD(TAG, "Client closed, %" PRIu32 " bytes sent to the printer", this->bytes_out_);
  this->client_.reset();
  this->high_freq_.stop();
}

void USBPrinter::read_client_() {
  const uint16_t mps = std::min<uint16_t>(this->out_ep_->wMaxPacketSize, usb_host::USB_MAX_PACKET_SIZE);
  // The socket is read until EAGAIN or until the transfers in flight hit the limit; read() is
  // tried every loop instead of waiting for ready(), which stays false over unread data
  while (this->out_inflight_.load() < MAX_OUT_INFLIGHT) {
    uint8_t buf[usb_host::USB_MAX_PACKET_SIZE];
    ssize_t n = this->client_->read(buf, mps);
    if (n == 0) {
      this->close_client_();
      return;
    }
    if (n < 0) {
      if (errno != EAGAIN && errno != EWOULDBLOCK) {
        ESP_LOGW(TAG, "Client read failed: %d", errno);
        this->close_client_();
      }
      return;
    }
    this->out_inflight_.fetch_add(1);
    // CALLBACK CONTEXT: USB task
    auto callback = [this](const usb_host::TransferStatus &status) {
      if (!status.success)
        this->out_failed_.store(true);
      // on_disconnected() zeroes the count before the flushed transfers report back
      uint8_t count = this->out_inflight_.load();
      while (count != 0 && !this->out_inflight_.compare_exchange_weak(count, count - 1)) {
      }
      App.wake_loop_threadsafe();
    };
    if (!this->transfer_out(this->out_ep_->bEndpointAddress, callback, buf, n)) {
      this->out_inflight_.fetch_sub(1);
      ESP_LOGE(TAG, "Bulk OUT submission failed, dropping the job");
      this->close_client_();
      return;
    }
    this->bytes_out_ += n;
  }
}

void USBPrinter::start_in_() {
  if (this->in_ep_ == nullptr || this->in_len_.load() != 0 || this->in_started_.exchange(true))
    return;
  // CALLBACK CONTEXT: USB task. Restarted from loop() once the data has been forwarded.
  auto callback = [this](const usb_host::TransferStatus &status) {
    if (!status.success) {
      // Stays started, so a failing endpoint is not resubmitted in a loop; reconnecting resets it
      ESP_LOGW(TAG, "Bulk IN failed: %X", status.error_code);
      return;
    }
    size_t len = std::min<size_t>(status.data_len, sizeof(this->in_data_));
    memcpy(this->in_data_, status.data, len);
    this->in_len_.store(len);
    this->in_started_.store(false);
    App.wake_loop_threadsafe();
  };
  const uint16_t mps = std::min<uint16_t>(this->in_ep_->wMaxPacketSize, usb_host::USB_MAX_PACKET_SIZE);
  if (!this->transfer_in(this->in_ep_->bEndpointAddress, callback, mps))
    this->in_started_.store(false);
}

void USBPrinter::forward_in_() {
  uint8_t len = this->in_len_.load();
  if (this->in_started_.load())
    return;
  if (len != 0) {
    // Status replies are a few dozen bytes; without a client, or past what the socket takes, they are dropped
    if (this->client_ != nullptr && this->client_->write(this->in_data_, len) < 0 && errno != EAGAIN &&
        errno != EWOULDBLOCK) {
      ESP_LOGW(TAG, "Client write failed: %d", errno);
      this->close_client_();
    }
    this->in_len_.store(0);
  }
  this->start_in_();
}

void USBPrinter::loop() {
  this->process_usb_events_();
  this->poll_listen_();
  const bool printer = this->out_ep_ != nullptr;
  if (this->client_ == nullptr && printer && this->listen_ != nullptr) {
    // Without a printer, connections wait in the backlog
    struct sockaddr_storage peer;
    socklen_t peer_len = sizeof(peer);
    this->client_ = this->listen_->accept_loop_monitored(reinterpret_cast<struct sockaddr *>(&peer), &peer_len);
    if (this->client_ != nullptr) {
      this->client_->setblocking(false);
      ESP_LOGD(TAG, "Client connected");
      this->bytes_out_ = 0;
      this->out_failed_.store(false);
      this->high_freq_.start();
    }
  }
  if (this->client_ != nullptr) {
    if (this->out_failed_.exchange(false)) {
      ESP_LOGW(TAG, "Bulk OUT transfer failed, dropping the job");
      this->close_client_();
    } else {
      this->read_client_();
    }
  }
  if (printer)
    this->forward_in_();
}

}  // namespace esphome::usb_printer
#endif
