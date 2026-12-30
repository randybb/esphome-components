import esphome.codegen as cg
from esphome.components import key_provider, sensor, uart
import esphome.config_validation as cv
from esphome.const import (
    CONF_BATTERY_LEVEL,
    CONF_ID,
    DEVICE_CLASS_BATTERY,
    STATE_CLASS_MEASUREMENT,
    UNIT_PERCENT,
)

CODEOWNERS = ["@randybb"]
DEPENDENCIES = ["uart"]
AUTO_LOAD = ["key_provider", "sensor"]

picocalc_keyboard_ns = cg.esphome_ns.namespace("picocalc_keyboard")
PicoCalcKeyboard = picocalc_keyboard_ns.class_(
    "PicoCalcKeyboard",
    cg.PollingComponent,
    uart.UARTDevice,
    key_provider.KeyProvider,
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(PicoCalcKeyboard),
            cv.Optional(CONF_BATTERY_LEVEL): sensor.sensor_schema(
                unit_of_measurement=UNIT_PERCENT,
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_BATTERY,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
        }
    )
    .extend(cv.polling_component_schema("60s"))  # battery poll
    .extend(uart.UART_DEVICE_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "picocalc_keyboard", require_tx=True, require_rx=True
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    if battery := config.get(CONF_BATTERY_LEVEL):
        cg.add(var.set_battery_sensor(await sensor.new_sensor(battery)))
