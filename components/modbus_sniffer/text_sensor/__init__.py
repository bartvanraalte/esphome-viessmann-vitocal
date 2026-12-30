import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC

from .. import CONF_MODBUS_SNIFFER_ID, ModbusSniffer

DEPENDENCIES = ["modbus_sniffer"]

CONF_LAST_OTHER_FRAME = "last_other_frame"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MODBUS_SNIFFER_ID): cv.use_id(ModbusSniffer),
        # The last valid frame from or to an address other than the server, as hex; published when it changes.
        cv.Optional(CONF_LAST_OTHER_FRAME): text_sensor.text_sensor_schema(
            icon="mdi:swap-horizontal", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_MODBUS_SNIFFER_ID])
    if conf := config.get(CONF_LAST_OTHER_FRAME):
        sens = await text_sensor.new_text_sensor(conf)
        cg.add(hub.set_last_other_frame_text_sensor(sens))
