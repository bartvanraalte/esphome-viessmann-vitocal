import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_CONFIG

from .. import CONF_KMBUS_ID, KMBus, kmbus_ns

DEPENDENCIES = ["kmbus"]

CONF_RESPOND = "respond"
CONF_EA1_RESPOND = "ea1_respond"

RespondSwitch = kmbus_ns.class_("RespondSwitch", switch.Switch, cg.Component)
Ea1RespondSwitch = kmbus_ns.class_("Ea1RespondSwitch", switch.Switch, cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_KMBUS_ID): cv.use_id(KMBus),
        # Off: the emulated Vitotrol stays silent, so the controller drops it and falls back to its curve.
        # Starts off after the first flash; afterwards it keeps its last state.
        cv.Optional(CONF_RESPOND): switch.switch_schema(
            RespondSwitch,
            icon="mdi:remote",
            entity_category=ENTITY_CATEGORY_CONFIG,
            default_restore_mode="RESTORE_DEFAULT_OFF",
        ).extend(cv.COMPONENT_SCHEMA),
        # On: answer as the EA1 (kmbus ea1:). Always off after a boot, so an experiment never outlives a reboot.
        cv.Optional(CONF_EA1_RESPOND): switch.switch_schema(
            Ea1RespondSwitch,
            icon="mdi:expansion-card",
            entity_category=ENTITY_CATEGORY_CONFIG,
            default_restore_mode="ALWAYS_OFF",
        ).extend(cv.COMPONENT_SCHEMA),
    }
)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_KMBUS_ID])
    if conf := config.get(CONF_RESPOND):
        sw = await switch.new_switch(conf)
        await cg.register_component(sw, conf)
        await cg.register_parented(sw, hub)
        cg.add(hub.set_respond(False))
    if conf := config.get(CONF_EA1_RESPOND):
        sw = await switch.new_switch(conf)
        await cg.register_component(sw, conf)
        await cg.register_parented(sw, hub)
