import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    DEVICE_CLASS_TEMPERATURE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_COUNTER,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_CELSIUS,
)

from .. import CONF_KMBUS_ID, KMBus

DEPENDENCIES = ["kmbus"]

_COUNTER = sensor.sensor_schema(
    icon=ICON_COUNTER,
    accuracy_decimals=0,
    state_class=STATE_CLASS_TOTAL_INCREASING,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)
_RATE = sensor.sensor_schema(
    icon="mdi:swap-horizontal",
    unit_of_measurement="1/min",
    accuracy_decimals=0,
    state_class=STATE_CLASS_MEASUREMENT,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)

TYPES = {
    # Every valid frame on the bus, and our answers; published every minute.
    "frames_per_minute": _RATE,
    "replies_per_minute": _RATE,
    # Counters since boot, published every 10 s while they change.
    "crc_errors": _COUNTER,
    # Our reply did not come back from the transceiver as sent: a collision, or no echo at all.
    "echo_errors": _COUNTER,
    # Received bytes that ended up in no frame: noise, a lost byte, or a pause inside a frame.
    "unparsed_bytes": _COUNTER,
    # The room temperature the emulated Vitotrol hands the controller; unknown while we stay silent.
    "room_temperature_sent": sensor.sensor_schema(
        unit_of_measurement=UNIT_CELSIUS,
        accuracy_decimals=1,
        device_class=DEVICE_CLASS_TEMPERATURE,
        state_class=STATE_CLASS_MEASUREMENT,
    ),
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_KMBUS_ID): cv.use_id(KMBus),
        **{cv.Optional(key): schema for key, schema in TYPES.items()},
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_KMBUS_ID])
    for key in TYPES:
        if key in config:
            sens = await sensor.new_sensor(config[key])
            cg.add(getattr(hub, f"set_{key}_sensor")(sens))
