import esphome.codegen as cg
from esphome.components import i2c
from esphome.components.const import CONF_ACCELEROMETER_RANGE, CONF_GYROSCOPE_RANGE
from esphome.components.motion import motion_schema, new_motion_component
import esphome.config_validation as cv
from esphome.types import ConfigType

from . import ICM20600Component, icm20600_ns

DEPENDENCIES = ["i2c"]

ICM20600AccelRange = icm20600_ns.enum("ICM20600AccelRange")
ACCEL_RANGE_OPTIONS = ICM20600AccelRange.options(
    "2G", "4G", "8G", "16G", prefix="ICM20600_ACCEL_RANGE_"
)

CONF_LOW_PASS_FILTER = "low_pass_filter"
ICM20600LowPassFilter = icm20600_ns.enum("ICM20600LowPassFilter")
# gyro bandwidth; the accelerometer filter is set to the nearest one
LOW_PASS_FILTER_OPTIONS = {
    f"{hz}HZ": getattr(ICM20600LowPassFilter, f"ICM20600_LPF_{hz}HZ")
    for hz in (250, 176, 92, 41, 20, 10, 5)
}

ICM20600GyroRange = icm20600_ns.enum("ICM20600GyroRange")
GYRO_RANGE_OPTIONS = {
    "250DPS": ICM20600GyroRange.ICM20600_GYRO_RANGE_250,
    "500DPS": ICM20600GyroRange.ICM20600_GYRO_RANGE_500,
    "1000DPS": ICM20600GyroRange.ICM20600_GYRO_RANGE_1000,
    "2000DPS": ICM20600GyroRange.ICM20600_GYRO_RANGE_2000,
}

# 0x69 on the Seeed Grove IMU 9DOF (ICM20600 + AK09918), 0x68 with AD0 low
CONFIG_SCHEMA = (
    motion_schema(ICM20600Component, has_accel=True, has_gyro=True)
    .extend(
        {
            cv.Optional(CONF_ACCELEROMETER_RANGE, default="2G"): cv.enum(
                ACCEL_RANGE_OPTIONS, upper=True
            ),
            cv.Optional(CONF_GYROSCOPE_RANGE, default="250DPS"): cv.enum(
                GYRO_RANGE_OPTIONS, upper=True
            ),
            cv.Optional(CONF_LOW_PASS_FILTER, default="10HZ"): cv.enum(
                LOW_PASS_FILTER_OPTIONS, upper=True, space=""
            ),
        }
    )
    .extend(i2c.i2c_device_schema(0x69))
)


async def to_code(config: ConfigType) -> None:
    var = await new_motion_component(config)
    await i2c.register_i2c_device(var, config)
    cg.add(var.set_accel_range(config[CONF_ACCELEROMETER_RANGE]))
    cg.add(var.set_gyro_range(config[CONF_GYROSCOPE_RANGE]))
    cg.add(var.set_low_pass_filter(config[CONF_LOW_PASS_FILTER]))
