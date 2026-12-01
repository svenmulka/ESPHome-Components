# *****************************************************************************
# wmbus_meter - ESPHome meter component
#
# YAML configuration:
#
#   wmbus_meter:
#     - id:           <component_id>    Required
#       source_id:    <source_id>       Optional if unambiguous
#       meter_id:     <hex_id | any>    Required
#       type:         <driver_name>     Required
#       key:          <hex_key>         Optional
#       on_telegram:  <automation>      Optional
#
# Notes:
#   - The meter ID is interpreted as a hexadecimal number.
#   - "any" disables meter ID filtering.
#   - The source can be wmbus_radio or mbus.
#   - The meter driver determines the available measurement fields.
#
# *****************************************************************************

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
from esphome.components.mqtt import MQTT_PUBLISH_ACTION_SCHEMA
from esphome.components.wmbus_common.drivers.loader import (
    AutoDriver,
    DriverManager,
    validate_meter_type,
)
from esphome.components.wmbus_common import FrameSource
from esphome.const import (
    CONF_ID,
    CONF_KEY,
    CONF_PAYLOAD,
    CONF_TRIGGER_ID,
    CONF_TYPE,
)
from esphome.core import HexInt

CONF_SOURCE_ID   = "source_id"
CONF_METER_ID    = "meter_id"
CONF_FIELDS      = "fields"
CONF_ON_TELEGRAM = "on_telegram"

CODEOWNERS = ["@kubasaw"]

DEPENDENCIES = []
AUTO_LOAD = ["sensor", "text_sensor"]

MULTI_CONF = True


wmbus_meter_ns = cg.esphome_ns.namespace("wmbus_meter")
Meter    = wmbus_meter_ns.class_("Meter", cg.Component)
MeterPtr = Meter.operator("ptr")

wmbus_ns = cg.esphome_ns.namespace("wmbus")
TelegramInfo    = wmbus_ns.class_("TelegramInfo")
TelegramInfoPtr = TelegramInfo.operator("ptr")

TelegramTrigger = wmbus_meter_ns.class_(
    "TelegramTrigger",
    automation.Trigger.template(MeterPtr, TelegramInfoPtr),
)


def hex_key_validator(key):
    try:
        key = cv.bind_key(key)
    except cv.Invalid as e:
        raise cv.Invalid(e.msg.replace("Bind key", "Key"))

    return bytes.fromhex(key)


def meter_id_validator(meter_id):
    """Validate a hexadecimal meter ID or accept 'any' as a wildcard."""
    
    meter_id = cv.string(meter_id).lower().removeprefix("0x")

    if meter_id in ("any", "*"):
        return None

    meter_id = cv.Length(1, 8)(meter_id)

    try:
        value = int(meter_id, 16)
    except ValueError:
        raise cv.Invalid("Meter ID must be a valid hexadecimal string")
    if value < 0:
        raise cv.Invalid("Meter ID must be a positive hexadecimal integer")

    return HexInt(value)


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(Meter),
        cv.GenerateID(CONF_SOURCE_ID): cv.use_id(FrameSource),
        cv.Required(CONF_METER_ID): meter_id_validator,
        cv.Required(CONF_TYPE): validate_meter_type,
        cv.Optional(CONF_KEY): cv.Any(
            cv.All(cv.string_strict, lambda s: s.encode().hex(), hex_key_validator),
            hex_key_validator,
        ),
        cv.Optional(CONF_ON_TELEGRAM): automation.validate_automation(
            {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(TelegramTrigger)},
        ),
    },
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    meter  = cg.new_Pvariable(config[CONF_ID])
    driver = config[CONF_TYPE]

    # `auto` detects the driver from the first telegram.
    if isinstance(driver, AutoDriver):
        spec = cg.RawExpression("nullptr")
    else:
        index = DriverManager.registry_index(driver)
        spec = cg.RawExpression(f"wmbus::registered_drivers[{index}] /* {driver.name} */")

    cg.add(meter.set_driver(spec))

    # Keep the default wildcard selection if no specific meter ID is configured.
    meter_id = config.get(CONF_METER_ID)
    if meter_id is not None:
        cg.add(meter.set_meter_id(meter_id))

    # Configure the encryption key only if explicitly provided.
    key = config.get(CONF_KEY)
    if key is not None:
        cg.add(meter.set_key(cg.ArrayInitializer(*map(HexInt, key))))

    source = await cg.get_variable(config[CONF_SOURCE_ID])
    cg.add(meter.set_source(source))
    await cg.register_component(meter, config)

    for conf in config.get(CONF_ON_TELEGRAM, []):
        trig = cg.new_Pvariable(conf[CONF_TRIGGER_ID], meter)
        await automation.build_automation(
            trig,
            [(MeterPtr, "meter"), (TelegramInfoPtr, "telegram")],
            conf,
        )


TELEGRAM_MQTT_PUBLISH_ACTION_SCHEMA = cv.All(
    MQTT_PUBLISH_ACTION_SCHEMA.extend(
        {
            cv.Optional(CONF_PAYLOAD): cv.invalid(
                "If you want to specify payload, use generic 'mqtt.publish' action"
            )
        }
    ),
    lambda c: {**c, CONF_PAYLOAD: cv.Lambda("return meter->as_json();")},
)


_MQTT_PUBLISH = automation.ACTION_REGISTRY["mqtt.publish"]

automation.register_action(
    "wmbus_meter.send_telegram_with_mqtt",
    _MQTT_PUBLISH.type_id,
    TELEGRAM_MQTT_PUBLISH_ACTION_SCHEMA,
    synchronous=True,
)(_MQTT_PUBLISH.fun)
