import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC

from .. import CONF_KMBUS_ID, KMBus

DEPENDENCIES = ["kmbus"]

TYPES = {
    # Receive only / Off / Silent: no room temperature from HA / Silent: room temperature stale /
    # Waiting for the master / Answering.
    "status": text_sensor.text_sensor_schema(
        icon="mdi:remote", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
    ),
    # The last master frame for our slot and our reply, as hex; at most one update per minute.
    "last_poll": text_sensor.text_sensor_schema(
        icon="mdi:package-down", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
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
            sens = await text_sensor.new_text_sensor(config[key])
            cg.add(getattr(hub, f"set_{key}_text_sensor")(sens))
