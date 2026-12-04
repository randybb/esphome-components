import esphome.codegen as cg
from esphome.components import binary_sensor, i2c, sensor
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_MAX_VALUE, CONF_MIN_VALUE, CONF_SWITCH

CODEOWNERS = ["@randybb"]
DEPENDENCIES = ["i2c"]
AUTO_LOAD = ["binary_sensor", "sensor"]
MULTI_CONF = True

CONF_BUTTONS = "buttons"
CONF_ENCODERS = "encoders"

m5stack_8encoder_ns = cg.esphome_ns.namespace("m5stack_8encoder")
Unit8Encoder = m5stack_8encoder_ns.class_(
    "Unit8Encoder", cg.PollingComponent, i2c.I2CDevice
)

# list position = channel
CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Unit8Encoder),
            # counter in detents (the unit counts 2 per detent), int32; with min/max held in that range (a position, e.g. 0..8)
            cv.Optional(CONF_ENCODERS): cv.All(
                cv.ensure_list(
                    sensor.sensor_schema(accuracy_decimals=0).extend(
                        {
                            cv.Optional(CONF_MIN_VALUE): cv.int_,
                            cv.Optional(CONF_MAX_VALUE): cv.int_,
                        }
                    )
                ),
                cv.Length(max=8),
            ),
            # encoder push buttons, true = pressed
            cv.Optional(CONF_BUTTONS): cv.All(
                cv.ensure_list(binary_sensor.binary_sensor_schema()),
                cv.Length(max=8),
            ),
            # the toggle switch on the unit
            cv.Optional(CONF_SWITCH): binary_sensor.binary_sensor_schema(),
        }
    )
    .extend(cv.polling_component_schema("20ms"))
    .extend(i2c.i2c_device_schema(0x41))
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await i2c.register_i2c_device(var, config)
    for i, conf in enumerate(config.get(CONF_ENCODERS, [])):
        cg.add(var.set_encoder(i, await sensor.new_sensor(conf)))
        if CONF_MIN_VALUE in conf or CONF_MAX_VALUE in conf:
            cg.add(var.set_range(i, conf.get(CONF_MIN_VALUE, -(2**31)), conf.get(CONF_MAX_VALUE, 2**31 - 1)))
    for i, conf in enumerate(config.get(CONF_BUTTONS, [])):
        cg.add(var.set_button(i, await binary_sensor.new_binary_sensor(conf)))
    if CONF_SWITCH in config:
        cg.add(var.set_switch(await binary_sensor.new_binary_sensor(config[CONF_SWITCH])))
