import esphome.codegen as cg
from esphome.components import select
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_CONFIG

from .. import (
    CONF_MAP,
    DATAPOINT_SCHEMA,
    FIELD_SCHEMA,
    field_expr,
    register_writable,
    validate_field,
    vitotronic_ns,
)

DEPENDENCIES = ["vitotronic"]

VitotronicSelect = vitotronic_ns.class_("VitotronicSelect", cg.Component, select.Select)

CONFIG_SCHEMA = cv.All(
    select.select_schema(VitotronicSelect, entity_category=ENTITY_CATEGORY_CONFIG)
    .extend(DATAPOINT_SCHEMA)
    .extend(FIELD_SCHEMA)
    # Raw value -> option text. Only these values can be written.
    .extend({cv.Required(CONF_MAP): cv.Schema({cv.int_: cv.string})}),
    validate_field(default_type="u8"),
)


async def to_code(config):
    options = config[CONF_MAP]
    var = await select.new_select(config, options=list(options.values()))
    cg.add(var.set_field(field_expr(config)))
    cg.add(var.set_values(list(options.keys())))
    await register_writable(var, config)
