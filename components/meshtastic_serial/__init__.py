from esphome import automation
import esphome.codegen as cg
from esphome.components import uart
import esphome.config_validation as cv
from esphome.const import (
    CONF_ALTITUDE,
    CONF_CHANNEL,
    CONF_CURRENT,
    CONF_HUMIDITY,
    CONF_ID,
    CONF_LATITUDE,
    CONF_LONGITUDE,
    CONF_PAYLOAD,
    CONF_PRESSURE,
    CONF_TEMPERATURE,
    CONF_TEXT,
    CONF_TO,
    CONF_VOLTAGE,
)
from esphome.types import ConfigType

CODEOWNERS = ["@randybb"]
DEPENDENCIES = ["uart"]

CONF_ENVIRONMENT = "environment"
CONF_GROUND_SPEED = "ground_speed"
CONF_GROUND_TRACK = "ground_track"
CONF_HOP_LIMIT = "hop_limit"
CONF_LIGHTNING_DISTANCE = "lightning_distance"
CONF_LIGHTNING_STRIKE_COUNT = "lightning_strike_count"
CONF_ON_MESSAGE = "on_message"
CONF_ON_PACKET = "on_packet"
CONF_ON_ACK = "on_ack"
CONF_ON_NODE = "on_node"
CONF_ON_LOG = "on_log"
CONF_ON_POSITION = "on_position"
CONF_ON_TELEMETRY = "on_telemetry"
CONF_PORTNUM = "portnum"
CONF_POWER = "power"
CONF_SATS_IN_VIEW = "sats_in_view"
CONF_WANT_ACK = "want_ack"
CONF_MESHTASTIC_SERIAL_ID = "meshtastic_serial_id"

BROADCAST = 0xFFFFFFFF
PORT_POSITION = 3
PORT_TELEMETRY = 67
PORT_PRIVATE_APP = 256

ns = cg.esphome_ns.namespace("meshtastic_serial")
MeshtasticSerial = ns.class_("MeshtasticSerial", cg.Component, uart.UARTDevice)
SendTextAction = ns.class_("SendTextAction", automation.Action)
SendPrivateAction = ns.class_("SendPrivateAction", automation.Action)
SendFieldsAction = ns.class_("SendFieldsAction", automation.Action)
RequestNodesAction = ns.class_("RequestNodesAction", automation.Action)
Wire = ns.enum("Wire", is_class=True)
Position = ns.struct("Position")
Telemetry = ns.struct("Telemetry")
Node = ns.struct("Node")
RxInfo = ns.struct("RxInfo")

# name: (field number, wire type, scale from the YAML unit), from meshtastic/protobufs mesh.proto and telemetry.proto
POSITION_FIELDS = {
    CONF_LATITUDE: (1, Wire.SFIXED, 1e7),  # latitude_i
    CONF_LONGITUDE: (2, Wire.SFIXED, 1e7),  # longitude_i
    CONF_ALTITUDE: (3, Wire.INT, 1),  # m above MSL
    CONF_GROUND_SPEED: (15, Wire.UINT, 1),  # km/h, as the firmware fills it from its GPS
    CONF_GROUND_TRACK: (16, Wire.UINT, 1e5),  # degrees, sent in 1e-5 degrees
    CONF_SATS_IN_VIEW: (19, Wire.UINT, 1),
}
# Telemetry oneof: group = the field number of the metrics message
TELEMETRY_GROUPS = {
    CONF_ENVIRONMENT: (
        3,
        {
            CONF_TEMPERATURE: (1, Wire.FLOAT, 1),  # °C
            CONF_HUMIDITY: (2, Wire.FLOAT, 1),  # relative_humidity, %
            CONF_PRESSURE: (3, Wire.FLOAT, 1),  # barometric_pressure, hPa
            CONF_VOLTAGE: (5, Wire.FLOAT, 1),
            CONF_CURRENT: (6, Wire.FLOAT, 1),
            CONF_LIGHTNING_STRIKE_COUNT: (40, Wire.UINT, 1),  # lightning_strike_count_1h
            CONF_LIGHTNING_DISTANCE: (41, Wire.FLOAT, 1),  # lightning_distance_km
        },
    ),
    CONF_POWER: (
        5,
        {
            f"ch{ch}_{kind}": (2 * ch - 1 + (kind == "current"), Wire.FLOAT, 1)
            for ch in (1, 2, 3)
            for kind in ("voltage", "current")
        },
    ),
}


def node_id(value):
    """!xxxxxxxx as the app shows it, or a number"""
    if isinstance(value, str) and value.startswith("!"):
        value = "0x" + value[1:]
    return cv.hex_uint32_t(value)


# trigger name -> getter, arguments
TRIGGERS = {
    CONF_ON_MESSAGE: ("get_message_trigger", [(cg.uint32, "from"), (cg.std_string, "text"), (RxInfo, "rx")]),
    CONF_ON_PACKET: (
        "get_packet_trigger",
        [
            (cg.uint32, "from"),
            (cg.uint32, "portnum"),
            (cg.std_vector.template(cg.uint8), "payload"),
            (RxInfo, "rx"),
        ],
    ),
    CONF_ON_POSITION: ("get_position_trigger", [(cg.uint32, "from"), (Position, "position"), (RxInfo, "rx")]),
    CONF_ON_TELEMETRY: ("get_telemetry_trigger", [(cg.uint32, "from"), (Telemetry, "telemetry"), (RxInfo, "rx")]),
    CONF_ON_NODE: ("get_node_trigger", [(Node, "node")]),
    # level: LogRecord.Level, 10 DEBUG ... 50 CRITICAL
    CONF_ON_LOG: ("get_log_trigger", [(cg.std_string, "message"), (cg.uint32, "level"), (cg.std_string, "source")]),
    # not "id": a lambda argument named id would hide id()
    CONF_ON_ACK: ("get_ack_trigger", [(cg.uint32, "packet_id"), (cg.uint32, "error"), (cg.uint32, "from")]),
}

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MeshtasticSerial),
            cv.Optional(CONF_HOP_LIMIT, default=3): cv.int_range(min=0, max=7),
            **{cv.Optional(key): automation.validate_automation(single=True) for key in TRIGGERS},
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA)
)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_hop_limit(config[CONF_HOP_LIMIT]))
    for key, (getter, args) in TRIGGERS.items():
        if key in config:
            await automation.build_automation(getattr(var, getter)(), args, config[key])


SEND_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.use_id(MeshtasticSerial),
        cv.Optional(CONF_TO, default=BROADCAST): cv.templatable(node_id),
        cv.Optional(CONF_CHANNEL, default=0): cv.templatable(cv.int_range(min=0, max=7)),
        # the destination (or for a broadcast a relay) confirms, on_ack fires with the result
        cv.Optional(CONF_WANT_ACK, default=False): cv.boolean,
    }
)


async def new_send_action(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg)
    await cg.register_parented(var, config[CONF_ID])
    cg.add(var.set_to(await cg.templatable(config[CONF_TO], args, cg.uint32)))
    cg.add(var.set_channel(await cg.templatable(config[CONF_CHANNEL], args, cg.uint8)))
    cg.add(var.set_want_ack(config[CONF_WANT_ACK]))
    return var


async def add_fields(var, args, group, fields, config):
    for key, (number, wire, scale) in fields.items():
        if key in config:
            value = await cg.templatable(config[key], args, cg.float_)
            cg.add(var.add_field(group, number, wire, scale, value))


@automation.register_action(
    "meshtastic_serial.send_text",
    SendTextAction,
    cv.maybe_simple_value(
        SEND_SCHEMA.extend({cv.Required(CONF_TEXT): cv.templatable(cv.string)}),
        key=CONF_TEXT,
    ),
    synchronous=True,
)
async def send_text_to_code(config, action_id, template_arg, args):
    var = await new_send_action(config, action_id, template_arg, args)
    cg.add(var.set_text(await cg.templatable(config[CONF_TEXT], args, cg.std_string)))
    return var


def payload_bytes(value):
    if isinstance(value, str):
        return list(value.encode())
    return cv.ensure_list(cv.hex_uint8_t)(value)


@automation.register_action(
    "meshtastic_serial.send_private",
    SendPrivateAction,
    SEND_SCHEMA.extend(
        {
            cv.Required(CONF_PAYLOAD): cv.templatable(payload_bytes),
            # PRIVATE_APP, 256-511 are free for private applications
            cv.Optional(CONF_PORTNUM, default=PORT_PRIVATE_APP): cv.int_range(min=1, max=511),
        }
    ),
    synchronous=True,
)
async def send_private_to_code(config, action_id, template_arg, args):
    var = await new_send_action(config, action_id, template_arg, args)
    cg.add(var.set_portnum(config[CONF_PORTNUM]))
    await automation.templatable_bytes(
        config[CONF_PAYLOAD],
        args,
        var.set_payload_template,
        var.set_payload_static,
        "meshtastic_serial_payload",
    )
    return var


@automation.register_action(
    "meshtastic_serial.send_position",
    SendFieldsAction,
    SEND_SCHEMA.extend(
        {
            cv.Required(CONF_LATITUDE): cv.templatable(cv.float_range(min=-90, max=90)),
            cv.Required(CONF_LONGITUDE): cv.templatable(cv.float_range(min=-180, max=180)),
            cv.Optional(CONF_ALTITUDE): cv.templatable(cv.float_),
            cv.Optional(CONF_GROUND_SPEED): cv.templatable(cv.positive_float),
            cv.Optional(CONF_GROUND_TRACK): cv.templatable(cv.float_range(min=0, max=360)),
            cv.Optional(CONF_SATS_IN_VIEW): cv.templatable(cv.positive_int),
        }
    ),
    synchronous=True,
)
async def send_position_to_code(config, action_id, template_arg, args):
    var = await new_send_action(config, action_id, template_arg, args)
    cg.add(var.set_portnum(PORT_POSITION))
    await add_fields(var, args, 0, POSITION_FIELDS, config)
    return var


def metrics_schema(fields):
    return cv.Schema({cv.Optional(key): cv.templatable(cv.float_) for key in fields})


@automation.register_action(
    "meshtastic_serial.send_telemetry",
    SendFieldsAction,
    cv.All(
        SEND_SCHEMA.extend(
            {
                cv.Optional(group): metrics_schema(fields)
                for group, (_, fields) in TELEMETRY_GROUPS.items()
            }
        ),
        cv.has_at_least_one_key(*TELEMETRY_GROUPS),
    ),
    synchronous=True,
)
async def send_telemetry_to_code(config, action_id, template_arg, args):
    var = await new_send_action(config, action_id, template_arg, args)
    cg.add(var.set_portnum(PORT_TELEMETRY))
    for group, (number, fields) in TELEMETRY_GROUPS.items():
        if group in config:
            await add_fields(var, args, number, fields, config[group])
    return var


@automation.register_action(
    "meshtastic_serial.request_nodes",
    RequestNodesAction,
    automation.maybe_simple_id({cv.GenerateID(): cv.use_id(MeshtasticSerial)}),
    synchronous=True,
)
async def request_nodes_to_code(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg)
    await cg.register_parented(var, config[CONF_ID])
    return var
