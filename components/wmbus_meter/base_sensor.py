# *****************************************************************************
# wmbus_meter - Common sensor configuration and registration
#
# Shared YAML parameters for sensor and text_sensor platforms:
#
#   parent_id:  <meter_id>       Required
#   field:      <field_name>     Required
#
# Notes:
#   - parent_id references a configured wmbus_meter component.
#   - field identifies a measurement field provided by the meter driver.
#   - Field names and types are validated against the selected driver.
#   - Validation distinguishes numeric fields from text fields.
#   - Sensors are registered as children of their parent meter.
#
# This module provides shared functionality and has no YAML platform of
# its own.
#
# *****************************************************************************

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv

from . import Meter, wmbus_meter_ns

CONF_PARENT_ID = "parent_id"
CONF_FIELD = "field"

BaseSensor = wmbus_meter_ns.class_("BaseSensor", cg.Component)

BASE_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_PARENT_ID): cv.use_id(Meter),
        cv.Required(CONF_FIELD): cv.string_strict,
    }
)


def get_driver(config):
    """Return the driver configured for the parent meter."""
    
    parent = config[CONF_PARENT_ID]
    fc = fv.full_config.get()
    parent_type_path = fc.get_path_for_id(parent)[:-1]
    return fc.get_config_for_path(parent_type_path)["type"]


def make_field_validator(kind):
    """Create a field validator for the specified measurement kind."""
    
    def field_validator(config):
        driver = get_driver(config)
        driver.request_field(config[CONF_FIELD], kind)

    return field_validator


async def register_meter(obj, config):
    """Register a sensor with its parent meter and assign the field name."""

    meter = await cg.get_variable(config[CONF_PARENT_ID])
    await cg.register_parented(obj, meter)
    cg.add(obj.set_field_name(config[CONF_FIELD]))
    await cg.register_component(obj, config)
