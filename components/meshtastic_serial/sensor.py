import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_TYPE,
    DEVICE_CLASS_ATMOSPHERIC_PRESSURE,
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_DISTANCE,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_HUMIDITY,
    DEVICE_CLASS_SIGNAL_STRENGTH,
    DEVICE_CLASS_SPEED,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    STATE_CLASS_MEASUREMENT,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_DECIBEL,
    UNIT_DECIBEL_MILLIWATT,
    UNIT_DEGREES,
    UNIT_HECTOPASCAL,
    UNIT_KILOMETER,
    UNIT_KILOMETER_PER_HOUR,
    UNIT_METER,
    UNIT_PERCENT,
    UNIT_SECOND,
    UNIT_VOLT,
)

from . import CONF_MESHTASTIC_SERIAL_ID, MeshtasticSerial, node_id, ns

DEPENDENCIES = ["meshtastic_serial"]

CONF_NODE = "node"

SensorType = ns.enum("SensorType", is_class=True)

V = (UNIT_VOLT, 2, DEVICE_CLASS_VOLTAGE)
A = (UNIT_AMPERE, 2, DEVICE_CLASS_CURRENT)
# type: (unit, accuracy_decimals, device_class)
TYPES = {
    "rssi": (UNIT_DECIBEL_MILLIWATT, 0, DEVICE_CLASS_SIGNAL_STRENGTH),
    "snr": (UNIT_DECIBEL, 1, None),
    "hops": (None, 0, None),
    "latitude": (UNIT_DEGREES, 6, None),
    "longitude": (UNIT_DEGREES, 6, None),
    "altitude": (UNIT_METER, 0, DEVICE_CLASS_DISTANCE),
    "ground_speed": (UNIT_KILOMETER_PER_HOUR, 0, DEVICE_CLASS_SPEED),
    "ground_track": (UNIT_DEGREES, 0, None),
    "sats_in_view": (None, 0, None),
    "battery_level": (UNIT_PERCENT, 0, DEVICE_CLASS_BATTERY),
    "voltage": V,
    "channel_utilization": (UNIT_PERCENT, 1, None),
    "air_util_tx": (UNIT_PERCENT, 1, None),
    "uptime": (UNIT_SECOND, 0, DEVICE_CLASS_DURATION),
    "temperature": (UNIT_CELSIUS, 1, DEVICE_CLASS_TEMPERATURE),
    "humidity": (UNIT_PERCENT, 0, DEVICE_CLASS_HUMIDITY),
    "pressure": (UNIT_HECTOPASCAL, 1, DEVICE_CLASS_ATMOSPHERIC_PRESSURE),
    "environment_voltage": V,
    "environment_current": A,
    "lightning_strike_count": (None, 0, None),
    "lightning_distance": (UNIT_KILOMETER, 0, DEVICE_CLASS_DISTANCE),
    **{f"ch{ch}_voltage": V for ch in (1, 2, 3)},
    **{f"ch{ch}_current": A for ch in (1, 2, 3)},
}


def type_schema(unit, decimals, device_class):
    kwargs = {"accuracy_decimals": decimals, "state_class": STATE_CLASS_MEASUREMENT}
    if unit is not None:
        kwargs["unit_of_measurement"] = unit
    if device_class is not None:
        kwargs["device_class"] = device_class
    return sensor.sensor_schema(**kwargs).extend(
        {
            cv.GenerateID(CONF_MESHTASTIC_SERIAL_ID): cv.use_id(MeshtasticSerial),
            cv.Required(CONF_NODE): node_id,
        }
    )


CONFIG_SCHEMA = cv.typed_schema(
    {key: type_schema(*value) for key, value in TYPES.items()},
    key=CONF_TYPE,
    lower=True,
)


async def to_code(config):
    var = await sensor.new_sensor(config)
    parent = await cg.get_variable(config[CONF_MESHTASTIC_SERIAL_ID])
    cg.add(parent.add_sensor(config[CONF_NODE], getattr(SensorType, config[CONF_TYPE].upper()), var))
