import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_TOTAL,
    DEVICE_CLASS_DATA_SIZE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_TOTAL_INCREASING,
)
from esphome.types import ConfigType

DEPENDENCIES = ["esp32", "modem"]

CONF_RECEIVED = "received"
CONF_SENT = "sent"
SENSORS = (CONF_TOTAL, CONF_RECEIVED, CONF_SENT)

ppp_data_ns = cg.esphome_ns.namespace("ppp_data")
PPPData = ppp_data_ns.class_("PPPData", cg.PollingComponent)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(PPPData),
            **{
                cv.Optional(key): sensor.sensor_schema(
                    unit_of_measurement="kB",
                    accuracy_decimals=0,
                    device_class=DEVICE_CLASS_DATA_SIZE,
                    state_class=STATE_CLASS_TOTAL_INCREASING,
                    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
                )
                for key in SENSORS
            },
        }
    ).extend(cv.polling_component_schema("60s")),
    cv.has_at_least_one_key(*SENSORS),
)


async def to_code(config: ConfigType) -> None:
    # PPP hands received packets straight to the IP stack, its netif has no input function to replace
    cg.add_build_flag("-Wl,--wrap=ppp_input")
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    for key in SENSORS:
        if sensor_config := config.get(key):
            sens = await sensor.new_sensor(sensor_config)
            cg.add(getattr(var, f"set_{key}_sensor")(sens))
