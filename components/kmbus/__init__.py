import esphome.codegen as cg
from esphome.components import sensor, uart
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_TIMEOUT, CONF_TX_PIN, CONF_UART_ID
import esphome.final_validate as fv

CODEOWNERS = ["@bartvanraalte"]
DEPENDENCIES = ["uart"]
AUTO_LOAD = ["sensor"]
MULTI_CONF = True

CONF_KMBUS_ID = "kmbus_id"
CONF_TRANSMIT = "transmit"
CONF_REPLY_DELAY = "reply_delay"
CONF_ECHO = "echo"
CONF_VITOTROL = "vitotrol"
CONF_ROOM_TEMPERATURE = "room_temperature"
CONF_DESIRED_TEMPERATURE = "desired_temperature"
CONF_TYPE_ID = "type_id"
CONF_SERIAL = "serial"
CONF_REGISTER_00 = "register_00"
CONF_SLOT = "slot"
CONF_EA1 = "ea1"

kmbus_ns = cg.esphome_ns.namespace("kmbus")
KMBus = kmbus_ns.class_("KMBus", cg.Component, uart.UARTDevice)

# The emulated Vitotrol 200-A (docs/km-bus.md). Defaults are what the WO1C accepted for
# WiFiVitotrol: class 0x11, slot 1 (heating circuit 1), type 0x34, serial 00 05.
VITOTROL_SCHEMA = cv.Schema(
    {
        # The room temperature to send, from HA (filtered there). Sent only while HA keeps it valid.
        cv.Required(CONF_ROOM_TEMPERATURE): cv.use_id(sensor.Sensor),
        # Optional: sent as the remote's room setpoint (whole °C), which the controller may adopt as its own.
        cv.Optional(CONF_DESIRED_TEMPERATURE): cv.use_id(sensor.Sensor),
        # Fail-safe: this long without a valid room temperature from a connected HA, and we stop answering
        # altogether, so the controller drops the remote and falls back to its heating curve.
        cv.Optional(CONF_TIMEOUT, default="30min"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(min=cv.TimePeriod(minutes=1), max=cv.TimePeriod(minutes=60)),
        ),
        cv.Optional(CONF_SLOT, default=1): cv.int_range(min=1, max=3),
        cv.Optional(CONF_TYPE_ID, default=0x34): cv.hex_uint8_t,
        cv.Optional(CONF_SERIAL, default=[0x00, 0x05]): cv.All(
            cv.ensure_list(cv.hex_uint8_t), cv.Length(min=2, max=2)
        ),
        cv.Optional(CONF_REGISTER_00, default=0x12): cv.hex_uint8_t,
    }
)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(KMBus),
            # Talking on the bus is an explicit choice; without it the component only listens (sniff).
            cv.Optional(CONF_TRANSMIT, default=False): cv.boolean,
            # Pause between the end of the master's frame and our reply. The master wants an answer within a
            # few ms (30-40 ms failed, openv #387); M-Bus lets a slave start after 11 bit times (9.2 ms), and
            # WiFiVitotrol, proven on a WO1C, answers about one byte time (9.2 ms) after the last byte.
            cv.Optional(CONF_REPLY_DELAY, default="10ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(max=cv.TimePeriod(milliseconds=25)),
            ),
            # The transceiver (TSS721) hears its own transmission; those bytes are matched against what we sent
            # and dropped. Off if the hardware has no echo.
            cv.Optional(CONF_ECHO, default=True): cv.boolean,
            cv.Optional(CONF_VITOTROL): VITOTROL_SCHEMA,
            # The EA1 role (ea1.h), experimental. Silent until its ea1_respond switch
            # is turned on (off after every boot); registers are set at runtime.
            cv.Optional(CONF_EA1): cv.Schema(
                {cv.Optional(CONF_SLOT, default=0x12): cv.hex_uint8_t}
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA),
    cv.only_on_esp32,
)


def _final_validate(config):
    transmit = config[CONF_TRANSMIT]
    uart.final_validate_device_schema(
        "kmbus",
        require_rx=True,
        require_tx=transmit,
        data_bits=8,
        parity="EVEN",
        stop_bits=1,
    )(config)
    # A tx_pin only with transmit: true, so a sniff config can never drive the transceiver by accident.
    full_config = fv.full_config.get()
    path = full_config.get_path_for_id(config[CONF_UART_ID])[:-1]
    if CONF_TX_PIN in full_config.get_config_for_path(path) and not transmit:
        raise cv.Invalid(
            "the uart has a tx_pin but kmbus is receive only: set 'transmit: true' to answer on the bus"
        )
    if CONF_VITOTROL in config and not transmit:
        raise cv.Invalid("vitotrol needs 'transmit: true'")
    if CONF_EA1 in config and not transmit:
        raise cv.Invalid("ea1 needs 'transmit: true'")
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_label(str(config[CONF_ID])))
    cg.add(var.set_transmit(config[CONF_TRANSMIT]))
    cg.add(var.set_reply_delay(config[CONF_REPLY_DELAY]))
    cg.add(var.set_echo(config[CONF_ECHO]))
    if vitotrol := config.get(CONF_VITOTROL):
        cg.add(
            var.set_room_temperature_sensor(
                await cg.get_variable(vitotrol[CONF_ROOM_TEMPERATURE])
            )
        )
        if CONF_DESIRED_TEMPERATURE in vitotrol:
            cg.add(
                var.set_desired_temperature_sensor(
                    await cg.get_variable(vitotrol[CONF_DESIRED_TEMPERATURE])
                )
            )
        cg.add(var.set_timeout(vitotrol[CONF_TIMEOUT]))
        sn1, sn2 = vitotrol[CONF_SERIAL]
        cg.add(
            var.set_vitotrol_identity(
                vitotrol[CONF_SLOT],
                vitotrol[CONF_TYPE_ID],
                sn1,
                sn2,
                vitotrol[CONF_REGISTER_00],
            )
        )
    if ea1 := config.get(CONF_EA1):
        cg.add(var.set_ea1_slot(ea1[CONF_SLOT]))
