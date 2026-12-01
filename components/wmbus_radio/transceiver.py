# *****************************************************************************
# wmbus_radio - Common SPI transceiver configuration
#
# Shared YAML parameters:
#
#   radio_id:   <transceiver_id>   Optional
#   reset_pin:  <gpio_pin>         Required
#   dio1_pin:   <gpio_pin>         Required
#   cs_pin:     <gpio_pin>         SPI configuration
#
# Notes:
#   - Provides the common configuration for supported SPI transceivers.
#   - Registers GPIO pins, the SPI device and the transceiver component.
#   - Hardware-specific parameters are added by the transceiver modules.
#   - radio_id identifies the transceiver instance, not the Radio source.
#   - SPI settings are inherited from the ESPHome SPI device schema.
#
# This module is not configured as a separate YAML component.
#
# *****************************************************************************

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import spi
from esphome.const import CONF_RESET_PIN

from .radio import radio_ns

CONF_RADIO_ID   = "radio_id"
CONF_RADIO_TYPE = "radio_type"
CONF_DIO1_PIN   = "dio1_pin"


def transceiver_schema(trx_name, schema):
    """Build the ESPHome schema for a specific SPI transceiver."""

    return (
        cv.Schema(
            {
                cv.GenerateID(CONF_RADIO_ID): cv.declare_id(
                    radio_ns.class_(
                        trx_name,
                        radio_ns.class_("Transceiver"),
                        spi.SPIDevice,
                        cg.Component,
                    )
                ),
                cv.Required(CONF_RESET_PIN): pins.internal_gpio_output_pin_schema,
                cv.Required(CONF_DIO1_PIN): pins.internal_gpio_input_pin_schema,
            }
        )
        .extend(spi.spi_device_schema())
        .extend(cv.COMPONENT_SCHEMA)
        .extend(schema)
    )


async def register_transceiver(config):
    """Create and configure the transceiver C++ component."""

    cg.add(cg.LineComment("wM-Bus Transceiver"))

    var = await cg.register_component(cg.new_Pvariable(config[CONF_RADIO_ID]), config)

    reset_pin = await cg.gpio_pin_expression(config[CONF_RESET_PIN])
    cg.add(var.set_reset_pin(reset_pin))

    dio1_pin = await cg.gpio_pin_expression(config[CONF_DIO1_PIN])
    cg.add(var.set_dio1_pin(dio1_pin))

    await spi.register_spi_device(var, config)

    return var
