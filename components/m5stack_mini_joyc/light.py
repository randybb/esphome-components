import esphome.codegen as cg
from esphome.components import light
import esphome.config_validation as cv
from esphome.const import CONF_OUTPUT_ID

from . import CONF_MINI_JOYC_ID, MiniJoyC, m5stack_mini_joyc_ns

MiniJoyCLight = m5stack_mini_joyc_ns.class_("MiniJoyCLight", light.LightOutput)

CONFIG_SCHEMA = light.RGB_LIGHT_SCHEMA.extend(
    {
        cv.GenerateID(CONF_OUTPUT_ID): cv.declare_id(MiniJoyCLight),
        cv.GenerateID(CONF_MINI_JOYC_ID): cv.use_id(MiniJoyC),
    }
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_OUTPUT_ID])
    await light.register_light(var, config)
    cg.add(var.set_parent(await cg.get_variable(config[CONF_MINI_JOYC_ID])))
