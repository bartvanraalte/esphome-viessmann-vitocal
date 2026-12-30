import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import (
    CONF_MAX_VALUE,
    CONF_MIN_VALUE,
    CONF_STEP,
    ENTITY_CATEGORY_CONFIG,
)

from .. import (
    CONF_ADD,
    CONF_SCALE,
    DATAPOINT_SCHEMA,
    FIELD_SCHEMA,
    field_expr,
    register_writable,
    validate_field,
    vitotronic_ns,
)

DEPENDENCIES = ["vitotronic"]

VitotronicNumber = vitotronic_ns.class_("VitotronicNumber", cg.Component, number.Number)


def validate_limits(config):
    if config[CONF_MIN_VALUE] >= config[CONF_MAX_VALUE]:
        raise cv.Invalid("min_value must be below max_value")
    return config


CONFIG_SCHEMA = cv.All(
    number.number_schema(VitotronicNumber, entity_category=ENTITY_CATEGORY_CONFIG)
    .extend(DATAPOINT_SCHEMA)
    .extend(FIELD_SCHEMA)
    .extend(
        {
            cv.Optional(CONF_SCALE, default=1.0): cv.float_,
            cv.Optional(CONF_ADD, default=0.0): cv.float_,
            # No defaults on purpose: every writable number states its own safe range.
            cv.Required(CONF_MIN_VALUE): cv.float_,
            cv.Required(CONF_MAX_VALUE): cv.float_,
            cv.Required(CONF_STEP): cv.positive_float,
        }
    ),
    validate_field(),
    validate_limits,
)


async def to_code(config):
    var = await number.new_number(
        config,
        min_value=config[CONF_MIN_VALUE],
        max_value=config[CONF_MAX_VALUE],
        step=config[CONF_STEP],
    )
    cg.add(var.set_field(field_expr(config)))
    cg.add(var.set_scale(config[CONF_SCALE]))
    cg.add(var.set_add(config[CONF_ADD]))
    cg.add(var.set_limits(config[CONF_MIN_VALUE], config[CONF_MAX_VALUE]))
    await register_writable(var, config)
