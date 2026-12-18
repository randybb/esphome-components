#include "meshtastic_serial.h"

#include <cinttypes>
#include <cstring>

#include "esphome/core/alloc_helpers.h"
#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::meshtastic_serial {

static const char *const TAG = "meshtastic_serial";

// From meshtastic/firmware src/mesh/StreamAPI.cpp, PhoneAPI.h and SerialModule.cpp, meshtastic/protobufs mesh.proto
static constexpr uint32_t NONCE_ONLY_CONFIG = 69420;  // SPECIAL_NONCE_ONLY_CONFIG: no node database
static constexpr uint32_t NONCE_ONLY_NODES = 69421;   // SPECIAL_NONCE_ONLY_NODES: only the node database
// the node drops the client after 15 min without a frame (SERIAL_CONNECTION_TIMEOUT)
static constexpr uint32_t HEARTBEAT_INTERVAL_MS = 60 * 1000;
// The node answers every heartbeat (queueStatus), so two missed answers mean it is gone
static constexpr uint32_t CONNECTION_TIMEOUT_MS = 150 * 1000;

static uint32_t get_le32(const uint8_t *p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}

// Minimal protobuf: walks the top level fields of a message.
struct Field {
  uint32_t number;
  uint64_t value;       // varint and fixed
  const uint8_t *data;  // length delimited
  size_t len;
};
static bool read_varint(const uint8_t *&p, const uint8_t *end, uint64_t &out) {
  out = 0;
  for (int shift = 0; p < end && shift < 64; shift += 7) {
    const uint8_t b = *p++;
    out |= uint64_t(b & 0x7F) << shift;
    if (!(b & 0x80))
      return true;
  }
  return false;
}
template<typename F> static bool for_each_field(const uint8_t *p, size_t len, F fn) {
  const uint8_t *end = p + len;
  while (p < end) {
    uint64_t tag;
    if (!read_varint(p, end, tag))
      return false;
    Field f{uint32_t(tag >> 3), 0, nullptr, 0};
    switch (tag & 7) {
      case 0:
        if (!read_varint(p, end, f.value))
          return false;
        break;
      case 1:
        if (end - p < 8)
          return false;
        f.value = get_le32(p) | uint64_t(get_le32(p + 4)) << 32;
        p += 8;
        break;
      case 2: {
        uint64_t n;
        if (!read_varint(p, end, n) || n > uint64_t(end - p))
          return false;
        f.data = p;
        f.len = n;
        p += n;
        break;
      }
      case 5:
        if (end - p < 4)
          return false;
        f.value = get_le32(p);
        p += 4;
        break;
      default:
        return false;
    }
    fn(f);
  }
  return true;
}
static void put_varint(std::string &out, uint64_t v) {
  do {
    uint8_t b = v & 0x7F;
    v >>= 7;
    out += char(v ? b | 0x80 : b);
  } while (v);
}
static void put_fixed32(std::string &out, uint32_t number, uint32_t v) {
  put_varint(out, number << 3 | 5);
  for (int i = 0; i < 4; i++)
    out += char(v >> (8 * i));
}
void put_bytes(std::string &out, uint32_t number, const std::string &value) {
  put_varint(out, number << 3 | 2);
  put_varint(out, value.size());
  out += value;
}
void put_field(std::string &out, uint32_t number, Wire wire, double value) {
  switch (wire) {
    case Wire::FLOAT: {
      const float f = value;
      uint32_t bits;
      memcpy(&bits, &f, sizeof(bits));
      put_fixed32(out, number, bits);
      break;
    }
    case Wire::UINT:
      put_varint(out, number << 3 | 0);
      put_varint(out, value <= 0 ? 0 : uint32_t(llround(value)));
      break;
    case Wire::INT:
      put_varint(out, number << 3 | 0);
      put_varint(out, uint64_t(int64_t(int32_t(llround(value)))));  // int32 is sign extended to 64 bits
      break;
    case Wire::SFIXED:
      put_fixed32(out, number, uint32_t(int32_t(llround(value))));
      break;
  }
}

static float as_float(uint64_t bits) {
  const uint32_t b = bits;
  float f;
  memcpy(&f, &b, sizeof(f));
  return f;
}
static std::string as_string(const Field &f) {
  return f.data == nullptr ? std::string() : std::string(reinterpret_cast<const char *>(f.data), f.len);
}

// mesh.proto Position
static Position decode_position(const uint8_t *data, size_t len) {
  Position p;
  for_each_field(data, len, [&](const Field &f) {
    switch (f.number) {
      case 1:
        p.latitude = int32_t(f.value) * 1e-7;
        break;
      case 2:
        p.longitude = int32_t(f.value) * 1e-7;
        break;
      case 3:
        p.altitude = int32_t(f.value);
        break;
      case 4:
        p.time = f.value;
        break;
      case 15:
        p.ground_speed = f.value;
        break;
      case 16:
        p.ground_track = f.value * 1e-5f;
        break;
      case 19:
        p.sats_in_view = f.value;
        break;
    }
  });
  return p;
}

// telemetry.proto DeviceMetrics
static void decode_device_metrics(Telemetry &t, const uint8_t *data, size_t len) {
  for_each_field(data, len, [&](const Field &f) {
    switch (f.number) {
      case 1:
        t.battery_level = f.value;
        break;
      case 2:
        t.voltage = as_float(f.value);
        break;
      case 3:
        t.channel_utilization = as_float(f.value);
        break;
      case 4:
        t.air_util_tx = as_float(f.value);
        break;
      case 5:
        t.uptime = f.value;
        break;
    }
  });
}

// telemetry.proto Telemetry with DeviceMetrics, EnvironmentMetrics and PowerMetrics
static Telemetry decode_telemetry(const uint8_t *data, size_t len) {
  Telemetry t;
  for_each_field(data, len, [&](const Field &m) {
    if (m.number == 1) {
      t.time = m.value;
    } else if (m.number == 2 && m.data != nullptr) {
      decode_device_metrics(t, m.data, m.len);
    } else if (m.number == 3 && m.data != nullptr) {
      for_each_field(m.data, m.len, [&](const Field &f) {
        switch (f.number) {
          case 1:
            t.temperature = as_float(f.value);
            break;
          case 2:
            t.humidity = as_float(f.value);
            break;
          case 3:
            t.pressure = as_float(f.value);
            break;
          case 5:
            t.environment_voltage = as_float(f.value);
            break;
          case 6:
            t.environment_current = as_float(f.value);
            break;
          case 40:
            t.lightning_strike_count = f.value;
            break;
          case 41:
            t.lightning_distance = as_float(f.value);
            break;
        }
      });
    } else if (m.number == 5 && m.data != nullptr) {
      for_each_field(m.data, m.len, [&](const Field &f) {
        if (f.number >= 1 && f.number <= 6)
          ((f.number & 1) ? t.ch_voltage : t.ch_current)[(f.number - 1) / 2] = as_float(f.value);
      });
    }
  });
  return t;
}

// mesh.proto User, as NodeInfo.user and the NODEINFO_APP payload
static void decode_user(Node &n, const uint8_t *data, size_t len) {
  for_each_field(data, len, [&](const Field &f) {
    if (f.number == 2)
      n.long_name = as_string(f);
    else if (f.number == 3)
      n.short_name = as_string(f);
    else if (f.number == 5)
      n.hw_model = f.value;
    else if (f.number == 7)
      n.role = f.value;
  });
}

// mesh.proto NodeInfo, the node's database entry
static Node decode_node_info(const uint8_t *data, size_t len) {
  Node n;
  for_each_field(data, len, [&](const Field &f) {
    switch (f.number) {
      case 1:
        n.num = f.value;
        break;
      case 2:
        if (f.data != nullptr)
          decode_user(n, f.data, f.len);
        break;
      case 3:
        if (f.data != nullptr)
          n.position = decode_position(f.data, f.len);
        break;
      case 4:
        n.snr = as_float(f.value);
        break;
      case 5:
        n.last_heard = f.value;
        break;
      case 6:
        if (f.data != nullptr)
          decode_device_metrics(n.telemetry, f.data, f.len);
        break;
      case 9:
        n.hops = f.value;
        break;
    }
  });
  return n;
}

std::string Node::id() const { return str_sprintf("!%08" PRIx32, this->num); }

void MeshtasticSerial::setup() {
  this->want_config_(NONCE_ONLY_CONFIG);
  this->set_interval(HEARTBEAT_INTERVAL_MS, [this]() {
    if (!this->listening_)
      return;
    if (this->connected_ && millis() - this->last_frame_ > CONNECTION_TIMEOUT_MS) {
      ESP_LOGW(TAG, "Node does not answer");
      this->connected_ = false;
    }
    if (!this->connected_) {
      this->want_config_(NONCE_ONLY_CONFIG);
      return;
    }
    std::string to_radio;
    put_bytes(to_radio, 7, {});  // ToRadio.heartbeat, nonce 0
    this->write_to_radio_(to_radio);
  });
}

void MeshtasticSerial::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Meshtastic serial:\n"
                "  Node: !%08" PRIx32 " (%s)\n"
                "  Hop limit: %u",
                this->node_num_, this->connected_ ? "connected" : "not connected", this->hop_limit_);
#ifdef USE_SENSOR
  for (const auto &s : this->sensors_)
    LOG_SENSOR("  ", "Sensor", s.sensor);
#endif
}

// After config_complete_id the node streams the packets it receives
void MeshtasticSerial::want_config_(uint32_t nonce) {
  std::string to_radio;
  put_varint(to_radio, 3 << 3 | 0);
  put_varint(to_radio, nonce);
  this->write_to_radio_(to_radio);
}

// The node hands every received packet to one client only (one queue for BLE, serial, ...): stop listening
// so the app on BLE gets them all. Sending still works, the node does not need a connection for that.
void MeshtasticSerial::set_listening(bool listening) {
  if (listening == this->listening_)
    return;
  this->listening_ = listening;
  if (listening) {
    ESP_LOGI(TAG, "Listening to the node");
    this->want_config_(NONCE_ONLY_CONFIG);
    return;
  }
  ESP_LOGI(TAG, "Not listening, the node's other clients get all packets");
  std::string to_radio;
  put_varint(to_radio, 4 << 3 | 0);  // ToRadio.disconnect
  put_varint(to_radio, 1);
  this->write_to_radio_(to_radio);
  this->connected_ = false;
}

void MeshtasticSerial::request_nodes() {
  ESP_LOGD(TAG, "Requesting the node database");
  this->want_config_(NONCE_ONLY_NODES);
}

void MeshtasticSerial::write_to_radio_(const std::string &to_radio) {
  if (to_radio.size() > MAX_FRAME) {
    ESP_LOGW(TAG, "ToRadio too long (%zu B)", to_radio.size());
    return;
  }
  uint8_t header[HEADER_SIZE] = {START1, START2};
  put_be16(header + 2, to_radio.size());
  this->write_array(header, sizeof(header));
  this->write_array(reinterpret_cast<const uint8_t *>(to_radio.data()), to_radio.size());
}

void MeshtasticSerial::loop() {
  this->read_frames(
      this->reader_,
      [this](const uint8_t *frame, size_t len) {
        this->handle_from_radio_(frame + HEADER_SIZE, len - HEADER_SIZE);
        return true;
      },
      App.get_loop_component_start_time(), this->last_rx_);
}

void MeshtasticSerial::handle_from_radio_(const uint8_t *data, size_t len) {
  this->last_frame_ = millis();
  for_each_field(data, len, [&](const Field &f) {
    switch (f.number) {
      case 2:  // packet
        if (f.data != nullptr)
          this->handle_packet_(f.data, f.len);
        break;
      case 3:  // my_info
        if (f.data != nullptr) {
          for_each_field(f.data, f.len, [&](const Field &i) {
            if (i.number == 1)
              this->node_num_ = i.value;
          });
        }
        break;
      case 4:  // node_info
        if (f.data != nullptr) {
          const Node n = decode_node_info(f.data, f.len);
          ESP_LOGD(TAG, "%s is %s (%s), %d hops, last heard %" PRIu32, n.id().c_str(), n.long_name.c_str(),
                   n.short_name.c_str(), n.hops, n.last_heard);
          RxInfo rx;
          rx.snr = n.snr;
          rx.hops = n.hops;
          this->publish_(n.num, &rx, &n.position, &n.telemetry);
          this->node_trigger_.trigger(n);
        }
        break;
      case 7:  // config_complete_id
        if (f.value == NONCE_ONLY_CONFIG) {
          this->connected_ = true;
          ESP_LOGI(TAG, "Connected to !%08" PRIx32, this->node_num_);
        }
        break;
      case 6:  // log_record, only with security.debug_log_api_enabled on the node
        if (f.data != nullptr) {
          std::string message, source;
          uint32_t level = 0;
          for_each_field(f.data, f.len, [&](const Field &l) {
            if (l.number == 1 && l.data != nullptr) {
              message.assign(reinterpret_cast<const char *>(l.data), l.len);
            } else if (l.number == 3 && l.data != nullptr) {
              source.assign(reinterpret_cast<const char *>(l.data), l.len);
            } else if (l.number == 4) {
              level = l.value;
            }
          });
          ESP_LOGV(TAG, "Node log %" PRIu32 " %s: %s", level, source.c_str(), message.c_str());
          this->log_trigger_.trigger(message, level, source);
        }
        break;
      case 8:  // rebooted: the node forgot us
        ESP_LOGI(TAG, "Node rebooted");
        this->connected_ = false;
        if (this->listening_)
          this->want_config_(NONCE_ONLY_CONFIG);
        break;
    }
  });
}

void MeshtasticSerial::handle_packet_(const uint8_t *data, size_t len) {
  uint32_t from = 0, portnum = 0, request_id = 0, hop_limit = 0, hop_start = 0;
  bool has_bitfield = false;
  int32_t rssi = 0;
  float snr = 0;
  const uint8_t *payload = nullptr;
  size_t payload_len = 0;
  RxInfo rx;
  for_each_field(data, len, [&](const Field &p) {
    switch (p.number) {
      case 1:
        from = p.value;
        break;
      case 2:
        rx.to = p.value;
        break;
      case 3:
        rx.channel = p.value;
        break;
      case 4:  // decoded
        if (p.data == nullptr)
          break;
        for_each_field(p.data, p.len, [&](const Field &d) {
          if (d.number == 1) {
            portnum = d.value;
          } else if (d.number == 2 && d.data != nullptr) {
            payload = d.data;
            payload_len = d.len;
          } else if (d.number == 6) {
            request_id = d.value;
          } else if (d.number == 9) {
            has_bitfield = true;
          }
        });
        break;
      case 6:
        rx.id = p.value;
        break;
      case 8:
        snr = as_float(p.value);
        break;
      case 9:
        hop_limit = p.value;
        break;
      case 12:
        rssi = int32_t(p.value);
        break;
      case 15:
        hop_start = p.value;
        break;
    }
  });
  if (portnum == 0)  // encrypted: not ours to read
    return;
  if (rssi != 0) {  // 0: not received by radio (our node, MQTT)
    rx.rssi = rssi;
    rx.snr = snr;
  }
  // as getHopsAway() in the firmware: hop_start 0 is only trusted from firmware that sends the bitfield
  if (hop_start >= hop_limit && (hop_start != 0 || has_bitfield))
    rx.hops = hop_start - hop_limit;
  ESP_LOGD(TAG, "!%08" PRIx32 " -> !%08" PRIx32 ": port %" PRIu32 ", %zu B, %.0f dBm, %d hops", from, rx.to, portnum,
           payload_len, rx.rssi, rx.hops);
  this->publish_(from, &rx, nullptr, nullptr);

  switch (portnum) {
    case PORT_TEXT_MESSAGE: {
      std::string text(reinterpret_cast<const char *>(payload), payload_len);
      ESP_LOGI(TAG, "!%08" PRIx32 ": %s", from, text.c_str());
      this->message_trigger_.trigger(from, text, rx);
      break;
    }
    case PORT_POSITION: {
      const Position p = decode_position(payload, payload_len);
      ESP_LOGI(TAG, "!%08" PRIx32 " at %.5f, %.5f, %.0f m", from, p.latitude, p.longitude, p.altitude);
      this->publish_(from, nullptr, &p, nullptr);
      this->position_trigger_.trigger(from, p, rx);
      break;
    }
    case PORT_TELEMETRY: {
      const Telemetry t = decode_telemetry(payload, payload_len);
      this->publish_(from, nullptr, nullptr, &t);
      this->telemetry_trigger_.trigger(from, t, rx);
      break;
    }
    case PORT_NODEINFO: {
      Node n;
      n.num = from;
      n.snr = rx.snr;
      n.hops = rx.hops;
      decode_user(n, payload, payload_len);
      ESP_LOGI(TAG, "%s is %s (%s)", n.id().c_str(), n.long_name.c_str(), n.short_name.c_str());
      this->node_trigger_.trigger(n);
      break;
    }
    case PORT_ROUTING:
      if (request_id != 0) {
        // an ACK (NONE) or NAK of a packet we sent with want_ack, from the destination or our node
        uint32_t error = 0;
        for_each_field(payload, payload_len, [&](const Field &r) {
          if (r.number == 3)
            error = r.value;
        });
        ESP_LOGD(TAG, "Packet %08" PRIx32 ": %s %" PRIu32 " from !%08" PRIx32, request_id, error == 0 ? "ACK" : "error",
                 error, from);
        this->ack_trigger_.trigger(request_id, error, from);
      }
      break;
  }
  this->packet_trigger_.trigger(from, portnum, std::vector<uint8_t>(payload, payload + payload_len), rx);
}

#ifdef USE_SENSOR
static float sensor_value(SensorType type, const RxInfo *rx, const Position *p, const Telemetry *t) {
  switch (type) {
    case SensorType::RSSI:
      return rx ? rx->rssi : NAN;
    case SensorType::SNR:
      return rx ? rx->snr : NAN;
    case SensorType::HOPS:
      return rx && rx->hops >= 0 ? rx->hops : NAN;
    case SensorType::LATITUDE:
      return p ? p->latitude : NAN;
    case SensorType::LONGITUDE:
      return p ? p->longitude : NAN;
    case SensorType::ALTITUDE:
      return p ? p->altitude : NAN;
    case SensorType::GROUND_SPEED:
      return p ? p->ground_speed : NAN;
    case SensorType::GROUND_TRACK:
      return p ? p->ground_track : NAN;
    case SensorType::SATS_IN_VIEW:
      return p && p->sats_in_view != 0 ? p->sats_in_view : NAN;
    case SensorType::BATTERY_LEVEL:
      return t ? t->battery_level : NAN;
    case SensorType::VOLTAGE:
      return t ? t->voltage : NAN;
    case SensorType::CHANNEL_UTILIZATION:
      return t ? t->channel_utilization : NAN;
    case SensorType::AIR_UTIL_TX:
      return t ? t->air_util_tx : NAN;
    case SensorType::UPTIME:
      return t ? t->uptime : NAN;
    case SensorType::TEMPERATURE:
      return t ? t->temperature : NAN;
    case SensorType::HUMIDITY:
      return t ? t->humidity : NAN;
    case SensorType::PRESSURE:
      return t ? t->pressure : NAN;
    case SensorType::ENVIRONMENT_VOLTAGE:
      return t ? t->environment_voltage : NAN;
    case SensorType::ENVIRONMENT_CURRENT:
      return t ? t->environment_current : NAN;
    case SensorType::LIGHTNING_STRIKE_COUNT:
      return t ? t->lightning_strike_count : NAN;
    case SensorType::LIGHTNING_DISTANCE:
      return t ? t->lightning_distance : NAN;
    case SensorType::CH1_VOLTAGE:
    case SensorType::CH2_VOLTAGE:
    case SensorType::CH3_VOLTAGE:
      return t ? t->ch_voltage[(uint8_t(type) - uint8_t(SensorType::CH1_VOLTAGE)) / 2] : NAN;
    case SensorType::CH1_CURRENT:
    case SensorType::CH2_CURRENT:
    case SensorType::CH3_CURRENT:
      return t ? t->ch_current[(uint8_t(type) - uint8_t(SensorType::CH1_CURRENT)) / 2] : NAN;
  }
  return NAN;
}
#endif

// Sensors of the node: each publishes only what this packet carried
void MeshtasticSerial::publish_(uint32_t from, const RxInfo *rx, const Position *position,
                                const Telemetry *telemetry) {
#ifdef USE_SENSOR
  for (const auto &s : this->sensors_) {
    if (s.node != from)
      continue;
    const float v = sensor_value(s.type, rx, position, telemetry);
    if (!std::isnan(v))
      s.sensor->publish_state(v);
  }
#endif
}

uint32_t MeshtasticSerial::send(uint32_t portnum, const std::string &payload, uint32_t to, uint8_t channel,
                                bool want_ack, bool want_response) {
  std::string decoded;
  put_varint(decoded, 1 << 3 | 0);
  put_varint(decoded, portnum);
  put_bytes(decoded, 2, payload);
  if (want_response) {
    put_varint(decoded, 3 << 3 | 0);
    put_varint(decoded, 1);
  }
  uint32_t id;
  do {
    id = random_uint32();
  } while (id == 0);
  std::string packet;
  put_fixed32(packet, 2, to);
  if (channel != 0) {
    put_varint(packet, 3 << 3 | 0);
    put_varint(packet, channel);
  }
  put_bytes(packet, 4, decoded);
  put_fixed32(packet, 6, id);
  // 0 means 0 hops for packets without want_ack, not the default
  put_varint(packet, 9 << 3 | 0);
  put_varint(packet, this->hop_limit_);
  if (want_ack) {
    put_varint(packet, 10 << 3 | 0);
    put_varint(packet, 1);
  }
  std::string to_radio;
  put_bytes(to_radio, 1, packet);
  if (to_radio.size() > MAX_FRAME) {
    ESP_LOGW(TAG, "Payload too long (%zu B)", payload.size());
    return 0;
  }
  ESP_LOGD(TAG, "Sending packet %08" PRIx32 " port %" PRIu32 " to !%08" PRIx32 ", %zu B%s", id, portnum, to,
           payload.size(), want_ack ? ", want ACK" : "");
  this->write_to_radio_(to_radio);
  this->last_id_ = id;
  return id;
}

}  // namespace esphome::meshtastic_serial
