#pragma once

#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "esphome/components/uart/uart.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/frame_reader.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif

namespace esphome::meshtastic_serial {

static constexpr uint32_t BROADCAST = 0xFFFFFFFF;
static constexpr uint32_t PORT_TEXT_MESSAGE = 1;
static constexpr uint32_t PORT_POSITION = 3;
static constexpr uint32_t PORT_NODEINFO = 4;
static constexpr uint32_t PORT_ROUTING = 5;
static constexpr uint32_t PORT_TELEMETRY = 67;
static constexpr size_t MAX_FRAME = 512;  // MAX_TO_FROM_RADIO_SIZE in the firmware
// StreamAPI framing (meshtastic/firmware src/mesh/StreamAPI.cpp): START1 START2 len16 BE, then the protobuf
static constexpr uint8_t START1 = 0x94;
static constexpr uint8_t START2 = 0xC3;
static constexpr size_t HEADER_SIZE = 4;

// How a packet reached the node
struct RxInfo {
  uint32_t to{BROADCAST};
  uint8_t channel{0};  // the node's channel index
  float rssi{NAN};     // dBm, NAN when unknown (our node, MQTT)
  float snr{NAN};      // dB
  int8_t hops{-1};     // hops away, -1 unknown
  uint32_t id{0};      // packet id
};

// A received Position, NAN / 0 where the sender left a field out
struct Position {
  double latitude{NAN};     // degrees
  double longitude{NAN};    // degrees
  float altitude{NAN};      // m above MSL
  float ground_speed{NAN};  // km/h
  float ground_track{NAN};  // degrees
  uint32_t sats_in_view{0};
  uint32_t time{0};  // s since 1970, 0 unknown
};

// A received Telemetry: one of its metrics per packet, the fields of the others stay NAN
struct Telemetry {
  uint32_t time{0};  // s since 1970, 0 unknown
  // device_metrics
  float battery_level{NAN};  // %, 101 is powered
  float voltage{NAN};
  float channel_utilization{NAN};  // %
  float air_util_tx{NAN};          // %
  float uptime{NAN};               // s
  // environment_metrics
  float temperature{NAN};  // °C
  float humidity{NAN};     // %
  float pressure{NAN};     // hPa
  float environment_voltage{NAN};
  float environment_current{NAN};
  float lightning_strike_count{NAN};  // in the last hour
  float lightning_distance{NAN};      // km
  // power_metrics, ch1..ch3
  float ch_voltage[3]{NAN, NAN, NAN};
  float ch_current[3]{NAN, NAN, NAN};
};

// A node from the node's database (request_nodes) or from a NodeInfo it received
struct Node {
  uint32_t num{0};
  std::string long_name;
  std::string short_name;
  uint16_t hw_model{0};  // HardwareModel enum
  uint8_t role{0};       // Config.DeviceConfig.Role
  // only from the database:
  float snr{NAN};
  int8_t hops{-1};
  uint32_t last_heard{0};  // s since 1970
  Position position;
  Telemetry telemetry;  // device metrics
  std::string id() const;  // !xxxxxxxx
};

enum class SensorType : uint8_t {
  RSSI,
  SNR,
  HOPS,
  LATITUDE,
  LONGITUDE,
  ALTITUDE,
  GROUND_SPEED,
  GROUND_TRACK,
  SATS_IN_VIEW,
  BATTERY_LEVEL,
  VOLTAGE,
  CHANNEL_UTILIZATION,
  AIR_UTIL_TX,
  UPTIME,
  TEMPERATURE,
  HUMIDITY,
  PRESSURE,
  ENVIRONMENT_VOLTAGE,
  ENVIRONMENT_CURRENT,
  LIGHTNING_STRIKE_COUNT,
  LIGHTNING_DISTANCE,
  CH1_VOLTAGE,
  CH1_CURRENT,
  CH2_VOLTAGE,
  CH2_CURRENT,
  CH3_VOLTAGE,
  CH3_CURRENT,
};

// A Meshtastic node with the Serial module in PROTO mode on a UART: we are its client (as the app over USB/BLE).
// The node does the radio, encryption, routing and relaying; we only send and receive decoded packets.
class MeshtasticSerial : public Component, public uart::UARTDevice {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void set_hop_limit(uint8_t hop_limit) { this->hop_limit_ = hop_limit; }
  // payload is the encoded Data.payload of the port; returns the packet id, 0 if it was not sent
  // want_response asks the destination to answer, e.g. an admin get request
  uint32_t send(uint32_t portnum, const std::string &payload, uint32_t to = BROADCAST, uint8_t channel = 0,
                bool want_ack = false, bool want_response = false);
  uint32_t send_text(const std::string &text, uint32_t to = BROADCAST, uint8_t channel = 0, bool want_ack = false) {
    return this->send(PORT_TEXT_MESSAGE, text, to, channel, want_ack);
  }
  // the node's database (names, last position, device metrics, SNR, hops): fires on_node for every node
  void request_nodes();
  // false until the node answered, and again when it stops answering (150 s)
  bool is_connected() const { return this->connected_; }
  // false disconnects from the node, so its other client (the app over BLE) gets every packet; send still works
  void set_listening(bool listening);
  bool is_listening() const { return this->listening_; }
  // our node number, 0 until the node told us
  uint32_t get_node_num() const { return this->node_num_; }
  // the id of the packet sent last, to match on_ack
  uint32_t get_last_id() const { return this->last_id_; }
#ifdef USE_SENSOR
  void add_sensor(uint32_t node, SensorType type, sensor::Sensor *s) { this->sensors_.push_back({node, type, s}); }
#endif

  Trigger<uint32_t, std::string, RxInfo> *get_message_trigger() { return &this->message_trigger_; }
  Trigger<uint32_t, uint32_t, std::vector<uint8_t>, RxInfo> *get_packet_trigger() { return &this->packet_trigger_; }
  Trigger<uint32_t, Position, RxInfo> *get_position_trigger() { return &this->position_trigger_; }
  Trigger<uint32_t, Telemetry, RxInfo> *get_telemetry_trigger() { return &this->telemetry_trigger_; }
  Trigger<Node> *get_node_trigger() { return &this->node_trigger_; }
  Trigger<std::string, uint32_t, std::string> *get_log_trigger() { return &this->log_trigger_; }
  Trigger<uint32_t, uint32_t, uint32_t> *get_ack_trigger() { return &this->ack_trigger_; }

 protected:
  void want_config_(uint32_t nonce);
  void write_to_radio_(const std::string &to_radio);
  void handle_from_radio_(const uint8_t *data, size_t len);
  void handle_packet_(const uint8_t *data, size_t len);
  void publish_(uint32_t from, const RxInfo *rx, const Position *position, const Telemetry *telemetry);

  uint8_t hop_limit_{3};
  uint32_t node_num_{0};
  uint32_t last_id_{0};
  bool connected_{false};
  bool listening_{true};
  LengthFrameReader<HEADER_SIZE + MAX_FRAME,
                    FrameFormat<FrameHeader<START1, START2>, PayloadLengthU16BE<LengthField{.offset = 2}>>>
      reader_;
  uint32_t last_rx_{0};
  uint32_t last_frame_{0};
#ifdef USE_SENSOR
  struct NodeSensor {
    uint32_t node;
    SensorType type;
    sensor::Sensor *sensor;
  };
  std::vector<NodeSensor> sensors_;
#endif
  Trigger<uint32_t, std::string, RxInfo> message_trigger_;
  Trigger<uint32_t, uint32_t, std::vector<uint8_t>, RxInfo> packet_trigger_;
  Trigger<uint32_t, Position, RxInfo> position_trigger_;
  Trigger<uint32_t, Telemetry, RxInfo> telemetry_trigger_;
  Trigger<Node> node_trigger_;
  Trigger<std::string, uint32_t, std::string> log_trigger_;
  Trigger<uint32_t, uint32_t, uint32_t> ack_trigger_;
};

// Protobuf encoding of one field from a number, the way the YAML gives every value
enum class Wire : uint8_t {
  FLOAT,   // float, fixed32
  UINT,    // uint32, varint
  INT,     // int32, varint (negative: 10 bytes)
  SFIXED,  // sfixed32
};
void put_field(std::string &out, uint32_t number, Wire wire, double value);
void put_bytes(std::string &out, uint32_t number, const std::string &value);

template<typename... Ts> class SendAction : public Action<Ts...>, public Parented<MeshtasticSerial> {
  TEMPLATABLE_VALUE(uint32_t, to)
  TEMPLATABLE_VALUE(uint8_t, channel)

 public:
  void set_want_ack(bool want_ack) { this->want_ack_ = want_ack; }

 protected:
  uint32_t send_(uint32_t portnum, const std::string &payload, const Ts &...x) {
    return this->parent_->send(portnum, payload, this->to_.value(x...), this->channel_.value(x...), this->want_ack_);
  }
  bool want_ack_{false};
};

template<typename... Ts> class SendTextAction : public SendAction<Ts...> {
  TEMPLATABLE_VALUE(std::string, text)

 public:
  void play(const Ts &...x) override { this->send_(PORT_TEXT_MESSAGE, this->text_.value(x...), x...); }
};

template<typename... Ts> class SendPrivateAction : public SendAction<Ts...> {
  TEMPLATABLE_BYTES(payload)

 public:
  void set_portnum(uint32_t portnum) { this->portnum_ = portnum; }
  void play(const Ts &...x) override {
    const std::vector<uint8_t> payload = this->payload_.value(x...);
    this->send_(this->portnum_, std::string(payload.begin(), payload.end()), x...);
  }

 protected:
  uint32_t portnum_{256};
};

// Position or Telemetry: fields of one message, a NAN value leaves its field out. Telemetry sends one packet per
// group (the metrics are a oneof), group 0 is the payload itself (Position).
template<typename... Ts> class SendFieldsAction : public SendAction<Ts...> {
 public:
  void set_portnum(uint32_t portnum) { this->portnum_ = portnum; }
  // codegen adds the fields sorted by group
  void add_field(uint8_t group, uint8_t number, Wire wire, float scale, TemplatableFn<float, Ts...> value) {
    this->fields_.push_back({group, number, wire, scale, value});
  }
  void play(const Ts &...x) override {
    std::string msg;
    for (size_t i = 0; i < this->fields_.size(); i++) {
      const Field &f = this->fields_[i];
      const float v = f.value.value(x...);
      if (!std::isnan(v))
        put_field(msg, f.number, f.wire, double(v) * f.scale);
      if (i + 1 < this->fields_.size() && this->fields_[i + 1].group == f.group)
        continue;
      if (!msg.empty()) {
        std::string payload;
        if (f.group == 0) {
          payload = std::move(msg);
        } else {
          put_bytes(payload, f.group, msg);
        }
        this->send_(this->portnum_, payload, x...);
      }
      msg.clear();
    }
  }

 protected:
  struct Field {
    uint8_t group;
    uint8_t number;
    Wire wire;
    float scale;  // YAML unit -> protobuf unit, e.g. 1e7 for latitude_i
    TemplatableFn<float, Ts...> value;
  };
  uint32_t portnum_{0};
  std::vector<Field> fields_;
};

template<typename... Ts> class RequestNodesAction : public Action<Ts...>, public Parented<MeshtasticSerial> {
 public:
  void play(const Ts &...x) override { this->parent_->request_nodes(); }
};

}  // namespace esphome::meshtastic_serial
