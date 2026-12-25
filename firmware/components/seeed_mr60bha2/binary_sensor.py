import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import CONF_HAS_TARGET, DEVICE_CLASS_OCCUPANCY

from . import CONF_MR60BHA2_ID, MR60BHA2Component

DEPENDENCIES = ["seeed_mr60bha2"]

CONF_PRIMARY_TARGET_ACTIVE = "primary_target_active"

MAX_TARGETS = 3

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MR60BHA2_ID): cv.use_id(MR60BHA2Component),
        cv.Optional(CONF_HAS_TARGET): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_OCCUPANCY, icon="mdi:motion-sensor"
        ),
        cv.Optional(CONF_PRIMARY_TARGET_ACTIVE): binary_sensor.binary_sensor_schema(
            icon="mdi:bullseye-arrow"
        ),
    }
).extend(
    {
        cv.Optional(f"target_{n + 1}_active"): binary_sensor.binary_sensor_schema(
            icon="mdi:radar"
        )
        for n in range(MAX_TARGETS)
    }
)


async def to_code(config):
    mr60bha2_component = await cg.get_variable(config[CONF_MR60BHA2_ID])

    if has_target_config := config.get(CONF_HAS_TARGET):
        sens = await binary_sensor.new_binary_sensor(has_target_config)
        cg.add(mr60bha2_component.set_has_target_binary_sensor(sens))
    if primary_target_active_config := config.get(CONF_PRIMARY_TARGET_ACTIVE):
        sens = await binary_sensor.new_binary_sensor(primary_target_active_config)
        cg.add(mr60bha2_component.set_primary_target_active_binary_sensor(sens))

    for n in range(MAX_TARGETS):
        if target_active_config := config.get(f"target_{n + 1}_active"):
            sens = await binary_sensor.new_binary_sensor(target_active_config)
            cg.add(mr60bha2_component.set_target_active_binary_sensor(n, sens))
