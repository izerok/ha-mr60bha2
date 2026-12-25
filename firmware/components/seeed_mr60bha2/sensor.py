import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_DISTANCE,
    DEVICE_CLASS_DISTANCE,
    ICON_COUNTER,
    ICON_HEART_PULSE,
    ICON_PULSE,
    ICON_SIGNAL,
    STATE_CLASS_MEASUREMENT,
    UNIT_BEATS_PER_MINUTE,
)

from . import CONF_MR60BHA2_ID, MR60BHA2Component

DEPENDENCIES = ["seeed_mr60bha2"]

CONF_BREATH_RATE = "breath_rate"
CONF_HEART_RATE = "heart_rate"
CONF_NUM_TARGETS = "num_targets"
CONF_TOTAL_PHASE = "total_phase"
CONF_BREATH_PHASE = "breath_phase"
CONF_HEART_PHASE = "heart_phase"
CONF_PRIMARY_TARGET = "primary_target"
CONF_X = "x"
CONF_Y = "y"
CONF_ANGLE = "angle"
CONF_DOPPLER_INDEX = "doppler_index"
CONF_CLUSTER_INDEX = "cluster_index"
CONF_PLACEMENT_SCORE = "placement_score"
CONF_PLACEMENT_PROGRESS = "placement_progress"
CONF_GHOST_RATE = "ghost_rate"
CONF_VITAL_VALIDITY = "vital_validity"
CONF_ANGLE_OFFSET = "angle_offset"
CONF_TARGET_JITTER = "target_jitter"
CONF_CALIBRATION_ERROR = "calibration_error"

MAX_TARGETS = 3


def target_sensor_schema():
    return cv.Schema(
        {
            cv.Optional(CONF_X): sensor.sensor_schema(
                device_class=DEVICE_CLASS_DISTANCE,
                accuracy_decimals=3,
                state_class=STATE_CLASS_MEASUREMENT,
                unit_of_measurement="m",
                icon="mdi:axis-x-arrow",
            ),
            cv.Optional(CONF_Y): sensor.sensor_schema(
                device_class=DEVICE_CLASS_DISTANCE,
                accuracy_decimals=3,
                state_class=STATE_CLASS_MEASUREMENT,
                unit_of_measurement="m",
                icon="mdi:axis-y-arrow",
            ),
            cv.Optional(CONF_DISTANCE): sensor.sensor_schema(
                device_class=DEVICE_CLASS_DISTANCE,
                accuracy_decimals=3,
                state_class=STATE_CLASS_MEASUREMENT,
                unit_of_measurement="m",
                icon="mdi:map-marker-distance",
            ),
            cv.Optional(CONF_ANGLE): sensor.sensor_schema(
                accuracy_decimals=1,
                state_class=STATE_CLASS_MEASUREMENT,
                unit_of_measurement="deg",
                icon="mdi:angle-acute",
            ),
            cv.Optional(CONF_DOPPLER_INDEX): sensor.sensor_schema(
                accuracy_decimals=0,
                state_class=STATE_CLASS_MEASUREMENT,
                icon="mdi:chart-timeline-variant",
            ),
            cv.Optional(CONF_CLUSTER_INDEX): sensor.sensor_schema(
                accuracy_decimals=0,
                state_class=STATE_CLASS_MEASUREMENT,
                icon="mdi:vector-polyline",
            ),
        }
    )


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MR60BHA2_ID): cv.use_id(MR60BHA2Component),
        cv.Optional(CONF_BREATH_RATE): sensor.sensor_schema(
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
            icon=ICON_PULSE,
        ),
        cv.Optional(CONF_HEART_RATE): sensor.sensor_schema(
            accuracy_decimals=0,
            icon=ICON_HEART_PULSE,
            state_class=STATE_CLASS_MEASUREMENT,
            unit_of_measurement=UNIT_BEATS_PER_MINUTE,
        ),
        cv.Optional(CONF_DISTANCE): sensor.sensor_schema(
            device_class=DEVICE_CLASS_DISTANCE,
            state_class=STATE_CLASS_MEASUREMENT,
            unit_of_measurement="cm",
            accuracy_decimals=3,
            icon=ICON_SIGNAL,
        ),
        cv.Optional(CONF_NUM_TARGETS): sensor.sensor_schema(
            accuracy_decimals=0,
            icon=ICON_COUNTER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TOTAL_PHASE): sensor.sensor_schema(
            accuracy_decimals=3,
            state_class=STATE_CLASS_MEASUREMENT,
            icon="mdi:sine-wave",
        ),
        cv.Optional(CONF_BREATH_PHASE): sensor.sensor_schema(
            accuracy_decimals=3,
            state_class=STATE_CLASS_MEASUREMENT,
            icon="mdi:waveform",
        ),
        cv.Optional(CONF_HEART_PHASE): sensor.sensor_schema(
            accuracy_decimals=3,
            state_class=STATE_CLASS_MEASUREMENT,
            icon="mdi:heart-pulse",
        ),
        cv.Optional(CONF_PLACEMENT_SCORE): sensor.sensor_schema(
            accuracy_decimals=0, icon="mdi:gauge", entity_category="diagnostic"
        ),
        cv.Optional(CONF_PLACEMENT_PROGRESS): sensor.sensor_schema(
            accuracy_decimals=0, unit_of_measurement="%", icon="mdi:progress-check", entity_category="diagnostic"
        ),
        cv.Optional(CONF_GHOST_RATE): sensor.sensor_schema(
            accuracy_decimals=1, unit_of_measurement="%", icon="mdi:ghost", entity_category="diagnostic"
        ),
        cv.Optional(CONF_VITAL_VALIDITY): sensor.sensor_schema(
            accuracy_decimals=1, unit_of_measurement="%", icon="mdi:heart-check", entity_category="diagnostic"
        ),
        cv.Optional(CONF_ANGLE_OFFSET): sensor.sensor_schema(
            accuracy_decimals=1, unit_of_measurement="deg", icon="mdi:angle-acute", entity_category="diagnostic"
        ),
        cv.Optional(CONF_TARGET_JITTER): sensor.sensor_schema(
            accuracy_decimals=1, unit_of_measurement="cm", icon="mdi:chart-scatter-plot", entity_category="diagnostic"
        ),
        cv.Optional(CONF_CALIBRATION_ERROR): sensor.sensor_schema(
            accuracy_decimals=1, unit_of_measurement="cm", icon="mdi:crosshairs", entity_category="diagnostic"
        ),
        cv.Optional(CONF_PRIMARY_TARGET): target_sensor_schema(),
    }
).extend(
    {
        cv.Optional(f"target_{n + 1}"): target_sensor_schema()
        for n in range(MAX_TARGETS)
    }
)


async def _register_target_sensors(target_config, index, mr60bha2_component):
    if x_config := target_config.get(CONF_X):
        sens = await sensor.new_sensor(x_config)
        cg.add(mr60bha2_component.set_target_x_sensor(index, sens))
    if y_config := target_config.get(CONF_Y):
        sens = await sensor.new_sensor(y_config)
        cg.add(mr60bha2_component.set_target_y_sensor(index, sens))
    if distance_config := target_config.get(CONF_DISTANCE):
        sens = await sensor.new_sensor(distance_config)
        cg.add(mr60bha2_component.set_target_distance_sensor(index, sens))
    if angle_config := target_config.get(CONF_ANGLE):
        sens = await sensor.new_sensor(angle_config)
        cg.add(mr60bha2_component.set_target_angle_sensor(index, sens))
    if doppler_config := target_config.get(CONF_DOPPLER_INDEX):
        sens = await sensor.new_sensor(doppler_config)
        cg.add(mr60bha2_component.set_target_doppler_index_sensor(index, sens))
    if cluster_config := target_config.get(CONF_CLUSTER_INDEX):
        sens = await sensor.new_sensor(cluster_config)
        cg.add(mr60bha2_component.set_target_cluster_index_sensor(index, sens))


async def _register_primary_target_sensors(target_config, mr60bha2_component):
    if x_config := target_config.get(CONF_X):
        sens = await sensor.new_sensor(x_config)
        cg.add(mr60bha2_component.set_primary_target_x_sensor(sens))
    if y_config := target_config.get(CONF_Y):
        sens = await sensor.new_sensor(y_config)
        cg.add(mr60bha2_component.set_primary_target_y_sensor(sens))
    if distance_config := target_config.get(CONF_DISTANCE):
        sens = await sensor.new_sensor(distance_config)
        cg.add(mr60bha2_component.set_primary_target_distance_sensor(sens))
    if angle_config := target_config.get(CONF_ANGLE):
        sens = await sensor.new_sensor(angle_config)
        cg.add(mr60bha2_component.set_primary_target_angle_sensor(sens))
    if doppler_config := target_config.get(CONF_DOPPLER_INDEX):
        sens = await sensor.new_sensor(doppler_config)
        cg.add(mr60bha2_component.set_primary_target_doppler_index_sensor(sens))
    if cluster_config := target_config.get(CONF_CLUSTER_INDEX):
        sens = await sensor.new_sensor(cluster_config)
        cg.add(mr60bha2_component.set_primary_target_cluster_index_sensor(sens))


async def to_code(config):
    mr60bha2_component = await cg.get_variable(config[CONF_MR60BHA2_ID])

    if breath_rate_config := config.get(CONF_BREATH_RATE):
        sens = await sensor.new_sensor(breath_rate_config)
        cg.add(mr60bha2_component.set_breath_rate_sensor(sens))
    if heart_rate_config := config.get(CONF_HEART_RATE):
        sens = await sensor.new_sensor(heart_rate_config)
        cg.add(mr60bha2_component.set_heart_rate_sensor(sens))
    if distance_config := config.get(CONF_DISTANCE):
        sens = await sensor.new_sensor(distance_config)
        cg.add(mr60bha2_component.set_distance_sensor(sens))
    if num_targets_config := config.get(CONF_NUM_TARGETS):
        sens = await sensor.new_sensor(num_targets_config)
        cg.add(mr60bha2_component.set_num_targets_sensor(sens))
    if total_phase_config := config.get(CONF_TOTAL_PHASE):
        sens = await sensor.new_sensor(total_phase_config)
        cg.add(mr60bha2_component.set_total_phase_sensor(sens))
    if breath_phase_config := config.get(CONF_BREATH_PHASE):
        sens = await sensor.new_sensor(breath_phase_config)
        cg.add(mr60bha2_component.set_breath_phase_sensor(sens))
    if heart_phase_config := config.get(CONF_HEART_PHASE):
        sens = await sensor.new_sensor(heart_phase_config)
        cg.add(mr60bha2_component.set_heart_phase_sensor(sens))
    for conf, setter in (
        (CONF_PLACEMENT_SCORE, "set_placement_score_sensor"),
        (CONF_PLACEMENT_PROGRESS, "set_placement_progress_sensor"),
        (CONF_GHOST_RATE, "set_ghost_rate_sensor"),
        (CONF_VITAL_VALIDITY, "set_vital_validity_sensor"),
        (CONF_ANGLE_OFFSET, "set_angle_offset_sensor"),
        (CONF_TARGET_JITTER, "set_target_jitter_sensor"),
        (CONF_CALIBRATION_ERROR, "set_calibration_error_sensor"),
    ):
        if cfg := config.get(conf):
            sens = await sensor.new_sensor(cfg)
            cg.add(getattr(mr60bha2_component, setter)(sens))
    if primary_target_config := config.get(CONF_PRIMARY_TARGET):
        await _register_primary_target_sensors(primary_target_config, mr60bha2_component)

    for n in range(MAX_TARGETS):
        if target_config := config.get(f"target_{n + 1}"):
            await _register_target_sensors(target_config, n, mr60bha2_component)
