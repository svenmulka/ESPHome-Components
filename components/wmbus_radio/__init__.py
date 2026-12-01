# *****************************************************************************
# wmbus_radio - ESPHome wireless M-Bus receiver component
#
# YAML configuration:
#
#   wmbus_radio:
#     - id:            <component_id>   Optional
#       radio_type:    <SX1276|SX1262>  Required
#       radio_id:      <transceiver_id> Optional
#       reset_pin:     <gpio_pin>       Required
#       dio1_pin:      <gpio_pin>       Required
#       cs_pin:        <gpio_pin>       SPI configuration
#       busy_pin:      <gpio_pin>       Required for SX1262
#       tcxo_voltage:  <voltage>        Optional, SX1262
#       rf_switch:     <boolean>        Optional, SX1262
#       use_dcdc:      <boolean>        Optional, SX1262
#       rx_boost:      <boolean>        Optional, SX1262
#       on_frame:      <automation>     Optional
#       on_packet:     <automation>     Optional
#
# Notes:
#   - Supports SX1276 and SX1262 transceivers via SPI.
#   - Multiple radio instances can be configured.
#   - Each radio is a FrameSource for wmbus_meter.
#   - Only the selected transceiver implementation is compiled.
#   - Hardware-specific options are validated by the transceiver module.
#   - SPI bus settings are provided by the standard ESPHome SPI schema.
#
# *****************************************************************************

from pathlib import Path

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.core import CORE

from . import transceiver_sx1262, transceiver_sx1276
from .radio import SCHEMA as RADIO_SCHEMA
from .radio import RadioComponent, register_radio
from .transceiver import CONF_RADIO_TYPE

__all__ = ["RadioComponent"]

CODEOWNERS = ["@kubasaw"]
DEPENDENCIES = ["esp32", "spi"]
AUTO_LOAD = ["wmbus_common"]
MULTI_CONF = True


TRANSCEIVERS = {
    module.__name__.split(".")[-1].removeprefix("transceiver_").upper(): module
    for module in (transceiver_sx1262, transceiver_sx1276)
}


CONFIG_SCHEMA = cv.typed_schema(
    {
        name: module.config_schema(name, RADIO_SCHEMA)
        for name, module in TRANSCEIVERS.items()
    },
    key=CONF_RADIO_TYPE,
    upper=True,
)


def FILTER_SOURCE_FILES():
    """Exclude C++ sources of transceivers not used in the YAML configuration."""

    used = {config[CONF_RADIO_TYPE] for config in CORE.config["wmbus_radio"]}
    return [
        Path(module.__file__).with_suffix(suffix).name
        for name, module in TRANSCEIVERS.items()
        if name not in used
        for suffix in (".cpp", ".h")
    ]


async def to_code(config):
    trx_var = await TRANSCEIVERS[config[CONF_RADIO_TYPE]].to_code(config)
    radio_var = await register_radio(config)

    cg.add(radio_var.set_transceiver(trx_var))
