import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_TYPE,
    DEVICE_CLASS_CONNECTIVITY,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

from .. import (
    CONF_VITOTRONIC_ID,
    DATAPOINT_SCHEMA,
    FIELD_SCHEMA,
    Vitotronic,
    field_expr,
    register_datapoint,
    validate_field,
    vitotronic_ns,
)

DEPENDENCIES = ["vitotronic"]

VitotronicBinarySensor = vitotronic_ns.class_(
    "VitotronicBinarySensor", cg.Component, binary_sensor.BinarySensor
)

# On when the field (default: the first byte) is non-zero.
DATAPOINT_CONFIG = cv.All(
    binary_sensor.binary_sensor_schema(VitotronicBinarySensor)
    .extend(DATAPOINT_SCHEMA)
    .extend(FIELD_SCHEMA),
    validate_field(default_type="u8"),
)

# Link status reported by the hub itself.
CONNECTED_CONFIG = binary_sensor.binary_sensor_schema(
    device_class=DEVICE_CLASS_CONNECTIVITY, entity_category=ENTITY_CATEGORY_DIAGNOSTIC
).extend({cv.GenerateID(CONF_VITOTRONIC_ID): cv.use_id(Vitotronic)})

CONFIG_SCHEMA = cv.typed_schema(
    {"datapoint": DATAPOINT_CONFIG, "connected": CONNECTED_CONFIG},
    default_type="datapoint",
)


async def to_code(config):
    var = await binary_sensor.new_binary_sensor(config)
    if config[CONF_TYPE] == "connected":
        hub = await cg.get_variable(config[CONF_VITOTRONIC_ID])
        cg.add(hub.set_connected_binary_sensor(var))
        return
    cg.add(var.set_field(field_expr(config)))
    await register_datapoint(var, config)
