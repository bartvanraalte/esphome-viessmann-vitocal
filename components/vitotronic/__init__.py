from esphome import automation
import esphome.codegen as cg
from esphome.components import uart
import esphome.config_validation as cv
from esphome.const import (
    CONF_ADDRESS,
    CONF_ID,
    CONF_LENGTH,
    CONF_OFFSET,
    CONF_TRIGGER_ID,
    CONF_UPDATE_INTERVAL,
)

CODEOWNERS = ["@bartvanraalte"]
DEPENDENCIES = ["uart"]
MULTI_CONF = False

CONF_VITOTRONIC_ID = "vitotronic_id"
CONF_EXPECTED_DEVICE_ID = "expected_device_id"
CONF_MIN_WRITE_INTERVAL = "min_write_interval"
CONF_MAX_WRITES_PER_DAY = "max_writes_per_day"
CONF_ON_WRITE = "on_write"
CONF_VALUE_TYPE = "value_type"
CONF_BIT_START = "bit_start"
CONF_BIT_LENGTH = "bit_length"
# Shared by the platforms.
CONF_SCALE = "scale"
CONF_ADD = "add"
CONF_MAP = "map"
MAX_DATA = 32  # P300_MAX_DATA in p300.h

vitotronic_ns = cg.esphome_ns.namespace("vitotronic")
Vitotronic = vitotronic_ns.class_("Vitotronic", cg.Component, uart.UARTDevice)
FieldSpec = vitotronic_ns.struct("FieldSpec")
WriteTrigger = vitotronic_ns.class_(
    "WriteTrigger", automation.Trigger.template(cg.std_string, cg.bool_)
)
ValueType = vitotronic_ns.enum("ValueType", is_class=True)

VALUE_TYPES = {
    "u8": (ValueType.U8, 1),
    "s8": (ValueType.S8, 1),
    "u16": (ValueType.U16, 2),
    "s16": (ValueType.S16, 2),
    "u32": (ValueType.U32, 4),
    "s32": (ValueType.S32, 4),
}

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Vitotronic),
            # Writes stay locked until the controller at 0x00F8 reports this id.
            cv.Required(CONF_EXPECTED_DEVICE_ID): cv.hex_uint16_t,
            # Per-address minimum time between writes, and a budget for all of them per 24 h
            # window: an automation stuck in a loop cannot wear out the controller's EEPROM.
            cv.Optional(
                CONF_MIN_WRITE_INTERVAL, default="15s"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_MAX_WRITES_PER_DAY, default=50): cv.int_range(
                min=1, max=500
            ),
            # Audit hook: `message` is a one-line record of every write attempt, `ok` its outcome.
            cv.Optional(CONF_ON_WRITE): automation.validate_automation(
                {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(WriteTrigger)}
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "vitotronic",
    baud_rate=4800,
    require_tx=True,
    require_rx=True,
    data_bits=8,
    parity="EVEN",
    stop_bits=2,
)

# Shared by every platform that reads a controller address. `length` is the block read from
# the controller; entities on the same address and length share one read.
DATAPOINT_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_VITOTRONIC_ID): cv.use_id(Vitotronic),
        cv.Required(CONF_ADDRESS): cv.hex_uint16_t,
        cv.Optional(CONF_LENGTH): cv.int_range(min=1, max=MAX_DATA),
        cv.Optional(CONF_UPDATE_INTERVAL, default="60s"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(min=cv.TimePeriod(seconds=5)),
        ),
    }
).extend(cv.COMPONENT_SCHEMA)

# Where the value sits in the block: an integer `value_type` at byte `offset`, or a bit field
# (numbered MSB-first, counted from the start of the block).
FIELD_SCHEMA = {
    cv.Optional(CONF_VALUE_TYPE): cv.one_of(*VALUE_TYPES, lower=True),
    cv.Optional(CONF_OFFSET, default=0): cv.int_range(min=0, max=MAX_DATA - 1),
    cv.Optional(CONF_BIT_START): cv.int_range(min=0, max=MAX_DATA * 8 - 1),
    cv.Optional(CONF_BIT_LENGTH): cv.int_range(min=1, max=32),
}


def field_end(config, prefix=""):
    if prefix + CONF_BIT_LENGTH in config:
        return (
            config[prefix + CONF_BIT_START] + config[prefix + CONF_BIT_LENGTH] + 7
        ) // 8
    return (
        config.get(prefix + CONF_OFFSET, 0)
        + VALUE_TYPES[config[prefix + CONF_VALUE_TYPE]][1]
    )


def validate_field(default_type=None, prefix=""):
    """Fill in the type/length defaults and check the field fits inside the block."""

    def validator(config):
        config = dict(config)
        bits = prefix + CONF_BIT_LENGTH in config
        if bits != (prefix + CONF_BIT_START in config):
            raise cv.Invalid(f"{prefix}bit_start and {prefix}bit_length go together")
        if not bits and prefix + CONF_VALUE_TYPE not in config:
            if default_type is None:
                raise cv.Invalid(
                    f"'{prefix}value_type' is required (u8/s8/u16/s16/u32/s32)"
                )
            config[prefix + CONF_VALUE_TYPE] = default_type
        if prefix == "":
            config.setdefault(CONF_LENGTH, field_end(config))
        if field_end(config, prefix) > config[CONF_LENGTH]:
            raise cv.Invalid(
                f"{prefix}field does not fit in a {config[CONF_LENGTH]}-byte block"
            )
        return config

    return validator


def field_expr(config, prefix=""):
    fields = [("offset", config.get(prefix + CONF_OFFSET, 0))]
    if prefix + CONF_VALUE_TYPE in config:
        fields.append(("type", VALUE_TYPES[config[prefix + CONF_VALUE_TYPE]][0]))
    if prefix + CONF_BIT_LENGTH in config:
        fields.append(("bit_start", config[prefix + CONF_BIT_START]))
        fields.append(("bit_length", config[prefix + CONF_BIT_LENGTH]))
    return cg.StructInitializer(FieldSpec, *fields)


async def register_writable(var, config):
    await register_datapoint(var, config)
    cg.add(var.set_hub(await cg.get_variable(config[CONF_VITOTRONIC_ID])))


async def register_datapoint(var, config):
    await cg.register_component(var, config)
    hub = await cg.get_variable(config[CONF_VITOTRONIC_ID])
    cg.add(var.set_address(config[CONF_ADDRESS]))
    cg.add(var.set_length(config[CONF_LENGTH]))
    cg.add(hub.register_datapoint(var))


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_expected_device_id(config[CONF_EXPECTED_DEVICE_ID]))
    cg.add(var.set_min_write_interval(config[CONF_MIN_WRITE_INTERVAL]))
    cg.add(var.set_max_writes_per_day(config[CONF_MAX_WRITES_PER_DAY]))
    for conf in config.get(CONF_ON_WRITE, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(
            trigger, [(cg.std_string, "message"), (cg.bool_, "ok")], conf
        )
