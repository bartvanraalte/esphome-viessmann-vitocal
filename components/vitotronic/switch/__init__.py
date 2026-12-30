import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import (
    CONF_ON_VALUE,
    CONF_RESTORE_MODE,
    CONF_TYPE,
    ENTITY_CATEGORY_CONFIG,
)

from .. import (
    CONF_VITOTRONIC_ID,
    DATAPOINT_SCHEMA,
    FIELD_SCHEMA,
    Vitotronic,
    field_expr,
    register_writable,
    validate_field,
    vitotronic_ns,
)

DEPENDENCIES = ["vitotronic"]

CONF_OFF_VALUE = "off_value"

VitotronicSwitch = vitotronic_ns.class_("VitotronicSwitch", cg.Component, switch.Switch)
WritesAllowedSwitch = vitotronic_ns.class_(
    "WritesAllowedSwitch", cg.Component, switch.Switch
)


def no_restore(config):
    # A restored switch would write to the controller at every boot.
    if config[CONF_RESTORE_MODE] != "DISABLED":
        raise cv.Invalid("controller switches must use restore_mode: DISABLED")
    return config


DATAPOINT_CONFIG = cv.All(
    switch.switch_schema(
        VitotronicSwitch,
        entity_category=ENTITY_CATEGORY_CONFIG,
        default_restore_mode="DISABLED",
    )
    .extend(DATAPOINT_SCHEMA)
    .extend(FIELD_SCHEMA)
    .extend(
        {
            cv.Optional(CONF_ON_VALUE, default=1): cv.int_,
            cv.Optional(CONF_OFF_VALUE, default=0): cv.int_,
        }
    ),
    validate_field(default_type="u8"),
    no_restore,
)

# Master switch for all writes: restored, and off until someone turns it on.
WRITES_ALLOWED_CONFIG = (
    switch.switch_schema(
        WritesAllowedSwitch,
        entity_category=ENTITY_CATEGORY_CONFIG,
        default_restore_mode="RESTORE_DEFAULT_OFF",
        icon="mdi:shield-lock-open",
    )
    .extend({cv.GenerateID(CONF_VITOTRONIC_ID): cv.use_id(Vitotronic)})
    .extend(cv.COMPONENT_SCHEMA)
)

CONFIG_SCHEMA = cv.typed_schema(
    {"datapoint": DATAPOINT_CONFIG, "writes_allowed": WRITES_ALLOWED_CONFIG},
    default_type="datapoint",
)


async def to_code(config):
    var = await switch.new_switch(config)
    if config[CONF_TYPE] == "writes_allowed":
        await cg.register_component(var, config)
        cg.add(var.set_hub(await cg.get_variable(config[CONF_VITOTRONIC_ID])))
        return
    cg.add(var.set_field(field_expr(config)))
    cg.add(var.set_values(config[CONF_ON_VALUE], config[CONF_OFF_VALUE]))
    await register_writable(var, config)
