import esphome.codegen as cg
from esphome.components import text_sensor, time as time_
import esphome.config_validation as cv
from esphome.const import (
    CONF_ADDRESS,
    CONF_LENGTH,
    CONF_TIME_ID,
    CONF_TYPE,
    CONF_UPDATE_INTERVAL,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

from .. import (
    CONF_MAP,
    CONF_VITOTRONIC_ID,
    DATAPOINT_SCHEMA,
    FIELD_SCHEMA,
    MAX_DATA,
    Vitotronic,
    field_expr,
    register_datapoint,
    validate_field,
    vitotronic_ns,
)

AUTO_LOAD = ["json"]
DEPENDENCIES = ["vitotronic"]

CONF_LEVELS = "levels"
CONF_WRITABLE = "writable"
CONF_MAX_DRIFT = "max_drift"
CLOCK_ADDRESS = 0x08E0
CLOCK_LENGTH = 8  # CLOCK_LENGTH in codec.h

VitotronicTextSensor = vitotronic_ns.class_(
    "VitotronicTextSensor", cg.Component, text_sensor.TextSensor
)
VitotronicTimeProgram = vitotronic_ns.class_(
    "VitotronicTimeProgram", cg.Component, text_sensor.TextSensor
)
VitotronicClock = vitotronic_ns.class_(
    "VitotronicClock", cg.Component, text_sensor.TextSensor
)
TextType = vitotronic_ns.enum("TextType", is_class=True)

# The whole block as hex bytes.
RAW_CONFIG = (
    text_sensor.text_sensor_schema(VitotronicTextSensor)
    .extend(DATAPOINT_SCHEMA)
    .extend({cv.Required(CONF_LENGTH): cv.int_range(min=1, max=MAX_DATA)})
)
# A field mapped to text via `map:`.
ENUM_CONFIG = cv.All(
    text_sensor.text_sensor_schema(VitotronicTextSensor)
    .extend(DATAPOINT_SCHEMA)
    .extend(FIELD_SCHEMA)
    .extend({cv.Required(CONF_MAP): cv.Schema({cv.int_: cv.string})}),
    validate_field(default_type="u8"),
)
DEVICE_INFO_CONFIG = text_sensor.text_sensor_schema(
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC
).extend({cv.GenerateID(CONF_VITOTRONIC_ID): cv.use_id(Vitotronic)})

# Audit trail: one line per write attempt, including refused ones.
LAST_WRITE_CONFIG = text_sensor.text_sensor_schema(
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC, icon="mdi:pencil-lock"
).extend({cv.GenerateID(CONF_VITOTRONIC_ID): cv.use_id(Vitotronic)})

# A weekly programme: seven 24-byte day blocks from `address` on (see vitotronic_time_program.h).
# The state is a summary; the full programme and writes go through API actions. Writes are only
# possible with `writable: true` and only with the listed levels.
TIME_PROGRAM_CONFIG = (
    text_sensor.text_sensor_schema(VitotronicTimeProgram, icon="mdi:calendar-clock")
    .extend(
        {
            cv.GenerateID(CONF_VITOTRONIC_ID): cv.use_id(Vitotronic),
            cv.Required(CONF_ADDRESS): cv.hex_uint16_t,
            cv.Optional(CONF_UPDATE_INTERVAL, default="10min"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=60)),
            ),
            cv.Optional(CONF_WRITABLE, default=False): cv.boolean,
            cv.Required(CONF_LEVELS): cv.Schema(
                {cv.int_range(min=0, max=255): cv.string}
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
)

# The controller's clock, kept within max_drift of `time_id` (read once a day plus on demand).
CLOCK_CONFIG = (
    text_sensor.text_sensor_schema(
        VitotronicClock,
        icon="mdi:clock-outline",
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    )
    .extend(
        {
            cv.GenerateID(CONF_VITOTRONIC_ID): cv.use_id(Vitotronic),
            cv.Required(CONF_TIME_ID): cv.use_id(time_.RealTimeClock),
            cv.Optional(CONF_MAX_DRIFT, default="60s"): cv.All(
                cv.positive_time_period_seconds, cv.Range(min=cv.TimePeriod(seconds=10))
            ),
            cv.Optional(CONF_UPDATE_INTERVAL, default="24h"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(hours=1)),
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
)

CONFIG_SCHEMA = cv.typed_schema(
    {
        "clock": CLOCK_CONFIG,
        "raw": RAW_CONFIG,
        "enum": ENUM_CONFIG,
        "device_info": DEVICE_INFO_CONFIG,
        "last_write": LAST_WRITE_CONFIG,
        "time_program": TIME_PROGRAM_CONFIG,
    },
    lower=True,
)


async def to_code(config):
    var = await text_sensor.new_text_sensor(config)
    if config[CONF_TYPE] == "device_info":
        hub = await cg.get_variable(config[CONF_VITOTRONIC_ID])
        cg.add(hub.set_device_info_text_sensor(var))
        return
    if config[CONF_TYPE] == "clock":
        await cg.register_component(var, config)
        hub = await cg.get_variable(config[CONF_VITOTRONIC_ID])
        cg.add(var.set_hub(hub))
        cg.add(var.set_time(await cg.get_variable(config[CONF_TIME_ID])))
        cg.add(var.set_max_drift(config[CONF_MAX_DRIFT].total_seconds))
        cg.add(var.set_address(CLOCK_ADDRESS))
        cg.add(var.set_length(CLOCK_LENGTH))
        cg.add(hub.register_datapoint(var))
        return
    if config[CONF_TYPE] == "time_program":
        await cg.register_component(var, config)
        hub = await cg.get_variable(config[CONF_VITOTRONIC_ID])
        cg.add(var.init(hub, config[CONF_ADDRESS]))
        cg.add(var.set_writable(config[CONF_WRITABLE]))
        for level, name in config[CONF_LEVELS].items():
            cg.add(var.add_level(level, name))
        return
    if config[CONF_TYPE] == "last_write":
        hub = await cg.get_variable(config[CONF_VITOTRONIC_ID])
        cg.add(hub.set_last_write_text_sensor(var))
        return
    if config[CONF_TYPE] == "enum":
        cg.add(var.set_text_type(TextType.ENUM))
        cg.add(var.set_field(field_expr(config)))
        for value, text in config[CONF_MAP].items():
            cg.add(var.add_option(value, text))
    else:
        cg.add(var.set_text_type(TextType.RAW))
    await register_datapoint(var, config)
