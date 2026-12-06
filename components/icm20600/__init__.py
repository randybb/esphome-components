import esphome.codegen as cg
from esphome.components import i2c
from esphome.components.motion import MotionComponent

CODEOWNERS = ["@randybb"]
DOMAIN = "icm20600"

CONF_ICM20600_ID = "icm20600_id"

icm20600_ns = cg.esphome_ns.namespace("icm20600")
ICM20600Component = icm20600_ns.class_(
    "ICM20600Component", MotionComponent, i2c.I2CDevice
)
