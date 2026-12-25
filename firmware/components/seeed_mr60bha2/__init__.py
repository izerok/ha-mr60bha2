import esphome.codegen as cg
from esphome.components import uart
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@izerok"]
DEPENDENCIES = ["uart"]
MULTI_CONF = True

mr60bha2_ns = cg.esphome_ns.namespace("seeed_mr60bha2")

MR60BHA2Component = mr60bha2_ns.class_(
    "MR60BHA2Component", cg.Component, uart.UARTDevice
)

CONF_MR60BHA2_ID = "mr60bha2_id"
CONF_VITAL_TIMEOUT = "vital_timeout"
CONF_TARGET_PUBLISH_INTERVAL = "target_publish_interval"
CONF_PHASE_PUBLISH_INTERVAL = "phase_publish_interval"
CONF_PRESENCE_HOLD = "presence_hold"
CONF_VITAL_SMOOTHING_ALPHA = "vital_smoothing_alpha"
CONF_VITAL_MAX_DISTANCE_CM = "vital_max_distance_cm"
CONF_SELF_CHECK_EMPTY_DURATION = "self_check_empty_duration"
CONF_SELF_CHECK_OCCUPIED_DURATION = "self_check_occupied_duration"
CONF_LANGUAGE = "language"
CONF_X_OFFSET = "x_offset"
CONF_Y_OFFSET = "y_offset"

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MR60BHA2Component),
            cv.Optional(CONF_VITAL_TIMEOUT, default="5s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_TARGET_PUBLISH_INTERVAL, default="500ms"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_PHASE_PUBLISH_INTERVAL, default="250ms"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_PRESENCE_HOLD, default="2s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_VITAL_SMOOTHING_ALPHA, default=0.35): cv.float_range(min=0.0, max=1.0),
            cv.Optional(CONF_VITAL_MAX_DISTANCE_CM, default=160.0): cv.float_range(min=0.0),
            cv.Optional(CONF_SELF_CHECK_EMPTY_DURATION, default="30s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_SELF_CHECK_OCCUPIED_DURATION, default="60s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_LANGUAGE, default="zh"): cv.one_of("zh", "en", lower=True),
            cv.Optional(CONF_X_OFFSET, default=0.0): cv.float_,
            cv.Optional(CONF_Y_OFFSET, default=0.0): cv.float_,
        }
    )
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "seeed_mr60bha2",
    require_tx=True,
    require_rx=True,
    baud_rate=115200,
    parity="NONE",
    stop_bits=1,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add(var.set_vital_timeout(config[CONF_VITAL_TIMEOUT].total_milliseconds))
    cg.add(var.set_target_publish_interval(config[CONF_TARGET_PUBLISH_INTERVAL].total_milliseconds))
    cg.add(var.set_phase_publish_interval(config[CONF_PHASE_PUBLISH_INTERVAL].total_milliseconds))
    cg.add(var.set_presence_hold(config[CONF_PRESENCE_HOLD].total_milliseconds))
    cg.add(var.set_vital_smoothing_alpha(config[CONF_VITAL_SMOOTHING_ALPHA]))
    cg.add(var.set_vital_max_distance_cm(config[CONF_VITAL_MAX_DISTANCE_CM]))
    cg.add(var.set_self_check_empty_duration(config[CONF_SELF_CHECK_EMPTY_DURATION].total_milliseconds))
    cg.add(var.set_self_check_occupied_duration(config[CONF_SELF_CHECK_OCCUPIED_DURATION].total_milliseconds))
    cg.add(var.set_language_zh(config[CONF_LANGUAGE] == "zh"))
    cg.add(var.set_xy_offset(config[CONF_X_OFFSET], config[CONF_Y_OFFSET]))
