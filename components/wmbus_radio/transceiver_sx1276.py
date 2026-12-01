# *****************************************************************************
# wmbus_radio - SX1276 transceiver
#
# YAML configuration:
#
#   wmbus_radio:
#     - radio_type: SX1276
#       reset_pin:  <gpio_pin>   Required
#       dio1_pin:   <gpio_pin>   Required
#       cs_pin:     <gpio_pin>   SPI configuration
#
# Notes:
#   - Uses the common SPI transceiver configuration.
#   - The former "irq_pin" option is renamed to "dio1_pin".
#   - The legacy option is scheduled for removal in ESPHome 2027.3.0.
#   - No additional SX1276-specific YAML options are defined.
#
# *****************************************************************************

from esphome import config_validation as cv
from esphome.const import CONF_IRQ_PIN

from .transceiver import CONF_DIO1_PIN, register_transceiver, transceiver_schema


def config_schema(radio_type, radio_schema):
    return cv.All(
        cv.rename_key(
            CONF_IRQ_PIN,
            CONF_DIO1_PIN,
            removed_in="2027.3.0",
            component="wmbus_radio",
        ),
        radio_schema.extend(transceiver_schema(radio_type, {})),
    )


to_code = register_transceiver
