import esphome.codegen as cg
from esphome.components import uart
import esphome.config_validation as cv
from esphome.const import CONF_ADDRESS, CONF_ID, CONF_TIMEOUT

CODEOWNERS = ["@bartvanraalte"]
DEPENDENCIES = ["uart"]
MULTI_CONF = True

CONF_MODBUS_SNIFFER_ID = "modbus_sniffer_id"
CONF_REGISTERS = "registers"

modbus_sniffer_ns = cg.esphome_ns.namespace("modbus_sniffer")
ModbusSniffer = modbus_sniffer_ns.class_(
    "ModbusSniffer", cg.PollingComponent, uart.UARTDevice
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ModbusSniffer),
            # The server whose read replies are decoded; frames of every other address are only counted and logged.
            cv.Required(CONF_ADDRESS): cv.int_range(min=1, max=247),
            # A register value older than this counts as unknown (the client stopped reading, or we stopped hearing).
            cv.Optional(
                CONF_TIMEOUT, default="60s"
            ): cv.positive_time_period_milliseconds,
            # Registers to keep for lambdas (get_register()); those of the sensors are kept anyway.
            cv.Optional(CONF_REGISTERS, default=[]): cv.ensure_list(cv.hex_uint16_t),
        }
    )
    .extend(cv.polling_component_schema("10s"))
    .extend(uart.UART_DEVICE_SCHEMA)
)


# Listening only: the uart needs an rx_pin, a tx_pin is optional (one that only holds a transceiver's driver off is
# fine, nothing is ever written).
FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "modbus_sniffer", require_rx=True
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_address(config[CONF_ADDRESS]))
    cg.add(var.set_timeout(config[CONF_TIMEOUT]))
    for reg in config[CONF_REGISTERS]:
        cg.add(var.add_register(reg))
