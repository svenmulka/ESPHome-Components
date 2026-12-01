# *****************************************************************************
# wmbus_meter - Numeric measurement sensors
#
# YAML configuration:
#
#   sensor:
#     - platform: wmbus_meter
#       parent_id:             <meter_id>       Required
#       field:                 <field_name>     Required
#       name:                  <sensor_name>    Optional
#       unit_of_measurement:   <unit>           Optional
#       accuracy_decimals:     <decimals>       Optional
#       device_class:          <device_class>   Optional
#       state_class:           <state_class>    Optional
#
# Notes:
#   - The field must be a numeric field supported by the meter driver.
#   - The field name may include a unit suffix defined by wmbusmeters.
#   - Units, precision, device class and state class are derived from
#     the field unit where supported.
#   - Explicit YAML settings override these automatic defaults.
#   - Additional standard ESPHome sensor options are supported.
#
# *****************************************************************************

from esphome import codegen as cg
from esphome import config_validation as cv
from esphome.components import sensor
from esphome.components.wmbus_common.drivers.loader import UNITS, FieldKind, Unit, split_unit

from esphome.const import (
    CONF_ACCURACY_DECIMALS,
    CONF_DEVICE_CLASS,
    CONF_STATE_CLASS,
    CONF_UNIT_OF_MEASUREMENT,
)

from . import wmbus_meter_ns
from .base_sensor import (
    BASE_SCHEMA,
    CONF_FIELD,
    BaseSensor,
    make_field_validator,
    register_meter,
)

RegularSensor = wmbus_meter_ns.class_("Sensor", BaseSensor, sensor.Sensor)

# -----------------------------------------------------------------------------
# Default sensor properties derived from the wmbusmeters unit.
#
# Format: Unit: (accuracy_decimals, device_class, state_class)
#
# None means that no default is defined for the corresponding property.
# Explicit YAML settings always take precedence.
#
# Cumulative volume and energy values are assumed to be increasing counters.
# For other applications, override the defaults in the sensor configuration.
# -----------------------------------------------------------------------------
UNIT_DEFAULTS = {
    Unit.M3:      (3, "water",             "total_increasing"),
    Unit.M3H:     (3, "volume_flow_rate",  "measurement"),

    Unit.KWH:     (3, "energy",            "total_increasing"),
    Unit.KVARH:   (3, None,                "total_increasing"),
    Unit.KVAH:    (3, None,                "total_increasing"),

    Unit.KW:      (3, "power",             "measurement"),
    Unit.KVAR:    (3, None,                "measurement"),
    Unit.KVA:     (3, None,                "measurement"),

    Unit.Ampere:  (3, "current",           "measurement"),
    Unit.FACTOR:  (3, None,                None),

    Unit.C:       (2, "temperature",       "measurement"),
    Unit.Volt:    (2, "voltage",           "measurement"),
    Unit.Hertz:   (2, "frequency",         "measurement"),
    Unit.BAR:     (2, "pressure",          "measurement"),

    Unit.RH:      (1, None,                "measurement"),
    Unit.DEGREE:  (1, None,                "measurement"),
    Unit.Year:    (1, None,                None),

    Unit.DBM:     (0, "signal_strength",   "measurement"),
}

# -----------------------------------------------------------------------------
# Apply defaults unless explicitly configured by the user.
# -----------------------------------------------------------------------------

def unit_defaults(config):
    _, unit = split_unit(config[CONF_FIELD])

    if unit:
        config.setdefault(CONF_UNIT_OF_MEASUREMENT, UNITS[unit].display)

    accuracy, device_class, state_class = UNIT_DEFAULTS.get(
        unit, (0, None, None)
    )

    config.setdefault(CONF_ACCURACY_DECIMALS, accuracy)

    if device_class is not None:
        config.setdefault(CONF_DEVICE_CLASS, device_class)

    if state_class is not None:
        config.setdefault(CONF_STATE_CLASS, state_class)

    return config


CONFIG_SCHEMA = cv.All(
    unit_defaults,
    BASE_SCHEMA.extend(sensor.sensor_schema(RegularSensor)),
)

FINAL_VALIDATE_SCHEMA = make_field_validator(FieldKind.Numeric)


async def to_code(config):
    cg.add_define("USE_WMBUS_METER_SENSOR")
    sensor_ = await sensor.new_sensor(config)
    await register_meter(sensor_, config)
