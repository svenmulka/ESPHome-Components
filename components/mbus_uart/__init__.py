# *****************************************************************************
# mbus_uart - Wired M-Bus interface using ESPHome UART
#
# YAML configuration:
#
#   uart:
#     - id:         <uart_id>       Required
#       tx_pin:     <gpio_pin>      UART configuration
#       rx_pin:     <gpio_pin>      UART configuration
#       baud_rate:  2400            Typical M-Bus setting
#       parity:     EVEN            Typical M-Bus setting
#
#   mbus_uart:
#     id:           <component_id>  Optional
#     uart_id:      <uart_id>       Required if not unambiguous
#     update_interval: 30s          Default: 30s
#     on_frame:                     Optional automation
#       - mark_as_handled: false    Default: false
#         then:
#           - logger.log:
#               level: WARN
#               format: "Frame: https://wmbusmeters.org/analyze/%s"
#               args: ["frame->as_hex().c_str()"]
#
# Notes:
#   - Provides wired M-Bus communication over an ESPHome UART interface.
#   - Implements the common FrameSource interface from wmbus_common.
#   - Periodically requests measurement data from the connected M-Bus meter.
#   - Receives complete M-Bus frames and forwards them to registered handlers.
#   - The on_frame automation exposes the received wmbus::Frame pointer.
#   - mark_as_handled prevents subsequent handlers from processing the frame
#     if they respect the handled flag.
#   - Uses the shared Telegram and MeterState decoding infrastructure.
#   - UART pins, baud rate and parity are configured by the ESPHome UART component.
#   - The component does not implement meter-specific DIF/VIF decoding.
#
# *****************************************************************************

import esphome.codegen as cg
import esphome.config_validation as cv

from esphome import automation
from esphome.const import CONF_ID
from esphome.const import CONF_TRIGGER_ID
from esphome.components import uart
from esphome.components.wmbus_common import FrameSource

DEPENDENCIES = ["uart", "wmbus_common"]

CONF_MARK_AS_HANDLED = "mark_as_handled"
CONF_ON_FRAME = "on_frame"

wmbus_ns = cg.esphome_ns.namespace("wmbus")
FramePtr     = wmbus_ns.class_("Frame").operator("ptr")
FrameTrigger = wmbus_ns.class_("FrameTrigger", automation.Trigger.template(FramePtr))


# Register the component as a UART device and a common M-Bus frame source.
mbus_ns = cg.esphome_ns.namespace("mbus_uart")
MBusComponent = mbus_ns.class_(
    "MBus",
    cg.PollingComponent,
    uart.UARTDevice,
    FrameSource,
)

CONFIG_SCHEMA = (
    cv.Schema({
        cv.GenerateID(): cv.declare_id(MBusComponent),
        cv.Optional(CONF_ON_FRAME): automation.validate_automation(
            {
                cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(FrameTrigger),
                cv.Optional(CONF_MARK_AS_HANDLED, default=False): cv.boolean,
            }
        ),
    })
    .extend(cv.polling_component_schema("30s"))
    .extend(uart.UART_DEVICE_SCHEMA)
)

async def to_code(config):
    """Create the M-Bus component and attach it to the configured UART."""
    
    var = cg.new_Pvariable(config[CONF_ID])

    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)

    for conf in config.get(CONF_ON_FRAME, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var, conf[CONF_MARK_AS_HANDLED])
        await automation.build_automation(
            trigger,
            [(FramePtr, "frame")],
            conf,
        )
