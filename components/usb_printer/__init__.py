import esphome.codegen as cg
from esphome.components import socket
from esphome.components.const import CONF_MANUFACTURER
from esphome.components.esp32 import (
    VARIANT_ESP32P4,
    VARIANT_ESP32S2,
    VARIANT_ESP32S3,
    only_on_variant,
)
from esphome.components.usb_host import (
    CONF_INTERFACE_DESCRIPTION,
    CONF_PID,
    CONF_PRODUCT,
    CONF_VID,
    USBClient,
    register_usb_client,
)
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_PORT

CODEOWNERS = ["@randybb"]
DEPENDENCIES = ["network", "usb_host"]
AUTO_LOAD = ["socket"]
MULTI_CONF = True

usb_printer_ns = cg.esphome_ns.namespace("usb_printer")
USBPrinter = usb_printer_ns.class_("USBPrinter", USBClient)

CONFIG_SCHEMA = cv.All(
    cv.COMPONENT_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(USBPrinter),
            # 0 matches any device; one without a printer interface is let go
            cv.Optional(CONF_VID, default=0): cv.hex_uint16_t,
            cv.Optional(CONF_PID, default=0): cv.hex_uint16_t,
            cv.Optional(CONF_MANUFACTURER): cv.string_strict,
            cv.Optional(CONF_PRODUCT): cv.string_strict,
            cv.Optional(CONF_INTERFACE_DESCRIPTION): cv.string_strict,
            cv.Optional(CONF_PORT, default=9100): cv.port,
        }
    ),
    only_on_variant(supported=[VARIANT_ESP32S2, VARIANT_ESP32S3, VARIANT_ESP32P4]),
    socket.consume_sockets(1, "usb_printer", socket.SocketType.TCP_LISTEN),
    socket.consume_sockets(1, "usb_printer"),
)


async def to_code(config):
    var = await register_usb_client(config)
    cg.add(var.set_port(config[CONF_PORT]))
