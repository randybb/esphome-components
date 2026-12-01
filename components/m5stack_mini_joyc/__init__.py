import esphome.codegen as cg
from esphome.components import binary_sensor, i2c, sensor
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_X, CONF_Y

CODEOWNERS = ["@randybb"]
DEPENDENCIES = ["i2c"]
AUTO_LOAD = ["binary_sensor", "light", "sensor"]
MULTI_CONF = True

CONF_BUTTON = "button"
CONF_MINI_JOYC_ID = "mini_joyc_id"

m5stack_mini_joyc_ns = cg.esphome_ns.namespace("m5stack_mini_joyc")
MiniJoyC = m5stack_mini_joyc_ns.class_(
    "MiniJoyC", cg.PollingComponent, i2c.I2CDevice
)

AXIS_SCHEMA = sensor.sensor_schema(accuracy_decimals=0)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MiniJoyC),
            # calibrated position, -512..511 (0 = centre)
            cv.Optional(CONF_X): AXIS_SCHEMA,
            cv.Optional(CONF_Y): AXIS_SCHEMA,
            cv.Optional(CONF_BUTTON): binary_sensor.binary_sensor_schema(),
        }
    )
    # one register per update (X, Y, button in turn)
    .extend(cv.polling_component_schema("20ms"))
    .extend(i2c.i2c_device_schema(0x54))
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await i2c.register_i2c_device(var, config)
    for key, setter in ((CONF_X, var.set_x), (CONF_Y, var.set_y)):
        if key in config:
            cg.add(setter(await sensor.new_sensor(config[key])))
    if CONF_BUTTON in config:
        cg.add(var.set_button(await binary_sensor.new_binary_sensor(config[CONF_BUTTON])))
