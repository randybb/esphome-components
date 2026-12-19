from esphome import automation
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@randybb"]

CONF_CHANNELS = "channels"
CONF_ON_MESSAGE = "on_message"
CONF_PAGE_TIMEOUT = "page_timeout"

cell_broadcast_ns = cg.esphome_ns.namespace("cell_broadcast")
CellBroadcast = cell_broadcast_ns.class_("CellBroadcast", cg.Component)
Message = cell_broadcast_ns.struct("Message")


def channel_range(value):
    """A message identifier 0-65535 or a range "4370-4395"."""
    if isinstance(value, int):
        return f"{cv.int_range(0, 65535)(value)}"
    parts = cv.string_strict(value).split("-")
    if len(parts) != 2:
        raise cv.Invalid(f"{value!r}: a channel number or a range like 4370-4395")
    first, last = (cv.int_range(0, 65535)(cv.int_(p.strip())) for p in parts)
    if first > last:
        raise cv.Invalid(f"{value!r}: the range is reversed")
    return f"{first}-{last}"


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(CellBroadcast),
        # EU-Alert and CMAS / WEA with their additional-language and public safety / test channels
        cv.Optional(CONF_CHANNELS, default=["4370-4399"]): cv.ensure_list(channel_range),
        cv.Optional(
            CONF_PAGE_TIMEOUT, default="15s"
        ): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_ON_MESSAGE): automation.validate_automation(single=True),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID], config[CONF_PAGE_TIMEOUT])
    await cg.register_component(var, config)
    cg.add(var.set_channels(",".join(config[CONF_CHANNELS])))
    if CONF_ON_MESSAGE in config:
        await automation.build_automation(
            var.get_message_trigger(), [(Message, "message")], config[CONF_ON_MESSAGE]
        )
