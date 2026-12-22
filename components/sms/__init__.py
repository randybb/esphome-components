from esphome import automation
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@randybb"]

CONF_ON_SMS = "on_sms"
CONF_PART_TIMEOUT = "part_timeout"

sms_ns = cg.esphome_ns.namespace("sms")
SmsComponent = sms_ns.class_("SmsComponent", cg.Component)
Sms = sms_ns.struct("Sms")

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(SmsComponent),
        cv.Optional(
            CONF_PART_TIMEOUT, default="60s"
        ): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_ON_SMS): automation.validate_automation(single=True),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID], config[CONF_PART_TIMEOUT])
    await cg.register_component(var, config)
    if CONF_ON_SMS in config:
        await automation.build_automation(
            var.get_sms_trigger(), [(Sms, "sms")], config[CONF_ON_SMS]
        )
