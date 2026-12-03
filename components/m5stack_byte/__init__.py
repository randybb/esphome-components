import esphome.codegen as cg
from esphome.components import binary_sensor, i2c
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@randybb"]
DEPENDENCIES = ["i2c"]
AUTO_LOAD = ["binary_sensor"]
MULTI_CONF = True

CONF_BUTTONS = "buttons"

m5stack_byte_ns = cg.esphome_ns.namespace("m5stack_byte")
UnitByte = m5stack_byte_ns.class_("UnitByte", cg.PollingComponent, i2c.I2CDevice)

# Unit ByteButton (0x47) or ByteSwitch (0x46): up to 8 inputs, list position = channel
CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(UnitByte),
            cv.Optional(CONF_BUTTONS): cv.All(
                cv.ensure_list(binary_sensor.binary_sensor_schema()),
                cv.Length(max=8),
            ),
        }
    )
    .extend(cv.polling_component_schema("20ms"))
    .extend(i2c.i2c_device_schema(0x47))
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await i2c.register_i2c_device(var, config)
    for i, conf in enumerate(config.get(CONF_BUTTONS, [])):
        cg.add(var.set_button(i, await binary_sensor.new_binary_sensor(conf)))
