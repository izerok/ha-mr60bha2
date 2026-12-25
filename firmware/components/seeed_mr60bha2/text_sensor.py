import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv

from . import CONF_MR60BHA2_ID, MR60BHA2Component

DEPENDENCIES = ["seeed_mr60bha2"]

CONF_TARGETS_JSON = "targets_json"
CONF_PLACEMENT_STATUS = "placement_status"
CONF_PLACEMENT_HINT = "placement_hint"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MR60BHA2_ID): cv.use_id(MR60BHA2Component),
        cv.Optional(CONF_TARGETS_JSON): text_sensor.text_sensor_schema(
            icon="mdi:code-json"
        ),
        cv.Optional(CONF_PLACEMENT_STATUS): text_sensor.text_sensor_schema(
            icon="mdi:radar", entity_category="diagnostic"
        ),
        cv.Optional(CONF_PLACEMENT_HINT): text_sensor.text_sensor_schema(
            icon="mdi:lightbulb-outline", entity_category="diagnostic"
        ),
    }
)


async def to_code(config):
    mr60bha2_component = await cg.get_variable(config[CONF_MR60BHA2_ID])

    if targets_json_config := config.get(CONF_TARGETS_JSON):
        sens = await text_sensor.new_text_sensor(targets_json_config)
        cg.add(mr60bha2_component.set_targets_json_text_sensor(sens))
    if cfg := config.get(CONF_PLACEMENT_STATUS):
        sens = await text_sensor.new_text_sensor(cfg)
        cg.add(mr60bha2_component.set_placement_status_text_sensor(sens))
    if cfg := config.get(CONF_PLACEMENT_HINT):
        sens = await text_sensor.new_text_sensor(cfg)
        cg.add(mr60bha2_component.set_placement_hint_text_sensor(sens))
