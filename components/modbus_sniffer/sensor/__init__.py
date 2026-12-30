import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_TYPE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_COUNTER,
    STATE_CLASS_TOTAL_INCREASING,
)

from .. import CONF_MODBUS_SNIFFER_ID, ModbusSniffer, modbus_sniffer_ns

DEPENDENCIES = ["modbus_sniffer"]

CONF_REGISTER = "register"
CONF_VALUE_TYPE = "value_type"

ValueType = modbus_sniffer_ns.enum("ValueType", is_class=True)
VALUE_TYPES = {"U_WORD": ValueType.U_WORD, "S_WORD": ValueType.S_WORD}

# Counters since boot, published every minute.
COUNTERS = ("frames", "other_frames", "unparsed_bytes")
_HUB = {cv.GenerateID(CONF_MODBUS_SNIFFER_ID): cv.use_id(ModbusSniffer)}
_COUNTER = sensor.sensor_schema(
    icon=ICON_COUNTER,
    accuracy_decimals=0,
    state_class=STATE_CLASS_TOTAL_INCREASING,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
).extend(_HUB)

CONFIG_SCHEMA = cv.typed_schema(
    {
        # A register of the server, raw; scale it with filters (multiply). Unknown while it isn't current.
        "register": sensor.sensor_schema()
        .extend(_HUB)
        .extend(
            {
                cv.Required(CONF_REGISTER): cv.hex_uint16_t,
                cv.Optional(CONF_VALUE_TYPE, default="U_WORD"): cv.enum(
                    VALUE_TYPES, upper=True
                ),
            }
        ),
        # Valid frames from or to the server, and to or from any other address.
        "frames": _COUNTER,
        "other_frames": _COUNTER,
        # Received bytes that ended up in no frame: after boot, noise or a lost byte.
        "unparsed_bytes": _COUNTER,
    },
    default_type="register",
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_MODBUS_SNIFFER_ID])
    sens = await sensor.new_sensor(config)
    if config[CONF_TYPE] in COUNTERS:
        cg.add(getattr(hub, f"set_{config[CONF_TYPE]}_sensor")(sens))
    else:
        cg.add(
            hub.add_register_sensor(
                config[CONF_REGISTER], config[CONF_VALUE_TYPE], sens
            )
        )
