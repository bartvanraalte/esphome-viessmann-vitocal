import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv

from .. import (
    CONF_ADD,
    CONF_BIT_LENGTH,
    CONF_BIT_START,
    CONF_SCALE,
    DATAPOINT_SCHEMA,
    FIELD_SCHEMA,
    field_expr,
    register_datapoint,
    validate_field,
    vitotronic_ns,
)

DEPENDENCIES = ["vitotronic"]

# Prefix of the sensor-status field options: status_bit_start, status_bit_length.
CONF_STATUS = "status_"

VitotronicSensor = vitotronic_ns.class_("VitotronicSensor", cg.Component, sensor.Sensor)

CONFIG_SCHEMA = cv.All(
    sensor.sensor_schema(VitotronicSensor)
    .extend(DATAPOINT_SCHEMA)
    .extend(FIELD_SCHEMA)
    .extend(
        {
            cv.Optional(CONF_SCALE, default=1.0): cv.float_,
            cv.Optional(CONF_ADD, default=0.0): cv.float_,
            # Sensor-status bit field in the same block; non-zero means the sensor is faulty or absent.
            cv.Optional(CONF_STATUS + CONF_BIT_START): cv.int_range(min=0, max=255),
            cv.Optional(CONF_STATUS + CONF_BIT_LENGTH): cv.int_range(min=1, max=8),
        }
    ),
    # No default type: signedness and width must be stated per datapoint.
    validate_field(),
    cv.has_none_or_all_keys(
        CONF_STATUS + CONF_BIT_START, CONF_STATUS + CONF_BIT_LENGTH
    ),
)


async def to_code(config):
    var = await sensor.new_sensor(config)
    cg.add(var.set_field(field_expr(config)))
    cg.add(var.set_scale(config[CONF_SCALE]))
    cg.add(var.set_add(config[CONF_ADD]))
    if CONF_STATUS + CONF_BIT_START in config:
        cg.add(var.set_status_field(field_expr(config, CONF_STATUS)))
    await register_datapoint(var, config)
