# *****************************************************************************
# wmbus_common - Shared M-Bus and wireless M-Bus protocol library
#
# YAML configuration:
#
#   wmbus_common:
#     id:       <component_id>    Optional
#     drivers:                    Optional, default: []
#       - name: <driver_name>     Required
#         fields:                 Optional, default: all
#           - <field_name>
#
# Alternative driver configuration:
#
#   drivers: all                  Include all available drivers
#   drivers:                      Include selected drivers with all fields
#     - <driver_name>
#
# Notes:
#   - Provides common frame, telegram and meter decoding functionality.
#   - Defines FrameSource for wmbus_radio, mbus and wmbus_meter.
#   - Manages the wmbusmeters driver registry and generated source files.
#   - Only requested drivers and measurement fields are included.
#   - "all" selects every available driver or field, respectively.
#   - A meter with "type: auto" requires compiled driver candidates.
#   - The component is independent of the physical M-Bus transport.
#
# *****************************************************************************

from pathlib import Path

import esphome.config_validation as cv
from esphome import codegen as cg
from esphome.const import CONF_ID, CONF_NAME
from esphome.core import CORE
from esphome.yaml_util import ESPHomeDumper

from .drivers.loader import GENERATED_DIR, AutoDriver, Driver, DriverManager, validate_driver_name

CODEOWNERS = ["@kubasaw"]
# to_json renders through ArduinoJson.
AUTO_LOAD = ["json"]

UPSTREAM_REF = (Path(__file__).parent / ".wmbusmeters_tag").read_text().strip()

CONF_ALL     = "all"
CONF_DRIVERS = "drivers"
CONF_FIELDS  = "fields"

wmbus_ns    = cg.global_ns.namespace("wmbus")
FrameSource = wmbus_ns.class_("FrameSource")

wmbus_common_ns = cg.esphome_ns.namespace("wmbus_common")
WMBusCommon = wmbus_common_ns.class_("WMBusCommon", cg.Component)

for driver_class in (Driver, AutoDriver):
    ESPHomeDumper.add_multi_representer(
        driver_class, lambda s, v: s.represent_stringify(v.name)
    )


def maybe_all(replacements):
    """Replace the 'all' keyword with the supplied driver or field list."""

    def validator(v):
        if v == CONF_ALL:
            return replacements
        else:
            return v

    return validator


def driver_field_validator(conf):
    """Validate the requested fields against the selected meter driver."""

    driver = conf[CONF_NAME]

    conf[CONF_FIELDS] = cv.All(
        maybe_all(driver.available_fields()),
        [driver.request_field],
    )(conf[CONF_FIELDS])

    return conf


DRIVER_ENTRY_SCHEMA = cv.maybe_simple_value(
    {
        cv.Required(CONF_NAME): validate_driver_name,
        cv.Optional(CONF_FIELDS, default=CONF_ALL): cv.valid,
    },
    driver_field_validator,
    key=CONF_NAME,
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(WMBusCommon),
        cv.Optional(CONF_DRIVERS, default=[]): cv.All(
            maybe_all(DriverManager.available_drivers), [DRIVER_ENTRY_SCHEMA]
        ),
    }
)


def validate_auto_has_candidates(config):
    """Ensure automatic driver detection has compiled driver candidates."""

    if DriverManager.auto_requested and not DriverManager.registered_drivers:
        raise cv.Invalid(
            "a meter with 'type: auto' picks among the drivers this firmware "
            "compiles, and this one compiles none -- name them under "
            "'wmbus_common: drivers:'"
        )

    return config


FINAL_VALIDATE_SCHEMA = validate_auto_has_candidates


async def to_code(config):
    # Host AES comes from OpenSSL; ESP32 uses mbedTLS.
    if CORE.is_host:
        cg.add_build_flag("-lcrypto")

    cg.add_define("WMBUSMETERS_VERSION", UPSTREAM_REF)
    DriverManager.sync_to_directory(CORE.relative_src_path(GENERATED_DIR))

    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
