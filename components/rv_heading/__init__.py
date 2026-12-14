from esphome import automation
import esphome.codegen as cg
from esphome.components import binary_sensor, motion, sensor, udp
import esphome.config_validation as cv
import esphome.const as const_mod
from esphome.const import (
    CONF_ID,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_MOVING,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
)
from esphome.core import CORE
from esphome.types import ConfigType

DEPENDENCIES = ["motion", "udp"]
AUTO_LOAD = ["sensor", "binary_sensor"]

DOMAIN = "rv_heading"

CONF_INVERT_YAW = "invert_yaw"
CONF_PERSIST_HEADING = "persist_heading"
CONF_HEADING = "heading"
CONF_DR_AGE = "dr_age"
CONF_HEADING_VALID = "heading_valid"
CONF_MOVING = "moving"
CONF_GPS_FIX_ACTIVE = "gps_fix_active"

STATE_CLASS_MEASUREMENT_ANGLE = getattr(
    const_mod, "STATE_CLASS_MEASUREMENT_ANGLE", STATE_CLASS_MEASUREMENT
)

rv_heading_ns = cg.esphome_ns.namespace("rv_heading")
RVHeadingComponent = rv_heading_ns.class_("RVHeadingComponent", cg.Component)
OnLevelCalibratedAction = rv_heading_ns.class_(
    "OnLevelCalibratedAction", automation.Action
)
ClearHeadingAction = rv_heading_ns.class_("ClearHeadingAction", automation.Action)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(RVHeadingComponent),
            cv.Required(motion.CONF_MOTION_ID): cv.use_id(motion.MotionComponent),
            cv.Optional(CONF_INVERT_YAW): cv.boolean,
            cv.Optional(CONF_PERSIST_HEADING, default=True): cv.boolean,
            cv.Optional(CONF_HEADING): sensor.sensor_schema(
                unit_of_measurement="°",
                icon="mdi:compass",
                accuracy_decimals=1,
                state_class=STATE_CLASS_MEASUREMENT_ANGLE,
            ),
            cv.Optional(CONF_DR_AGE): sensor.sensor_schema(
                unit_of_measurement="s",
                icon="mdi:timer-outline",
                accuracy_decimals=0,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
                state_class=STATE_CLASS_MEASUREMENT,
            ),
            cv.Optional(CONF_HEADING_VALID): binary_sensor.binary_sensor_schema(
                icon="mdi:compass-outline",
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(CONF_MOVING): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_MOVING,
            ),
            cv.Optional(CONF_GPS_FIX_ACTIVE): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_CONNECTIVITY,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
        }
    )
    .extend(udp.UDP_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA)
)


def _det3(m: list[float]) -> float:
    return (
        m[0] * (m[4] * m[8] - m[5] * m[7])
        - m[1] * (m[3] * m[8] - m[5] * m[6])
        + m[2] * (m[3] * m[7] - m[4] * m[6])
    )


def _final_validate(config: ConfigType) -> None:
    motion_id = config[motion.CONF_MOTION_ID]
    motion_conf = motion.get_motion_config(motion_id)
    if not motion_conf.get(motion.KEY_GYROSCOPE, False):
        raise cv.Invalid(
            "The motion device does not measure angular rate (gyroscope), required for rv_heading",
            path=[motion.CONF_MOTION_ID],
        )

    if axis_map := motion_conf.get(motion.CONF_AXIS_MAP):
        mat = motion._axis_map_to_matrix(axis_map)
    elif transform_matrix := motion_conf.get(motion.CONF_TRANSFORM_MATRIX):
        mat = list(transform_matrix)
    else:
        mat = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]

    auto_invert = _det3(mat) < 0.0
    CORE.data.setdefault(DOMAIN, {})[str(config[CONF_ID])] = auto_invert


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    auto_invert = CORE.data.get(DOMAIN, {}).get(str(config[CONF_ID]), False)
    if CONF_INVERT_YAW in config:
        invert_yaw = auto_invert ^ bool(config[CONF_INVERT_YAW])
    else:
        invert_yaw = auto_invert

    cg.add(var.set_invert_yaw(invert_yaw))
    cg.add(var.set_persist_heading(config[CONF_PERSIST_HEADING]))

    motion_var = await cg.get_variable(config[motion.CONF_MOTION_ID])
    cg.add(var.set_motion_parent(motion_var))
    if hasattr(motion, "DATA_PUBLISHER"):
        from esphome.automation import parent_ref

        motion.DATA_PUBLISHER.add(
            motion_var, parent_ref(var).on_motion_data(motion.DATA)
        )
    else:
        cg.add(
            motion_var.add_listener(
                cg.RawExpression(
                    f"[](const esphome::motion::MotionData &d) {{ {var}->on_motion_data(d); }}"
                )
            )
        )

    udp_var = await cg.get_variable(config[udp.CONF_UDP_ID])
    cg.add(udp_var.set_should_listen())
    cg.add(var.set_udp_parent(udp_var))

    for key, setter in (
        (CONF_HEADING, "set_heading_sensor"),
        (CONF_DR_AGE, "set_dr_age_sensor"),
    ):
        if conf := config.get(key):
            sens = await sensor.new_sensor(conf)
            cg.add(getattr(var, setter)(sens))

    for key, setter in (
        (CONF_HEADING_VALID, "set_heading_valid_sensor"),
        (CONF_MOVING, "set_moving_sensor"),
        (CONF_GPS_FIX_ACTIVE, "set_gps_fix_active_sensor"),
    ):
        if conf := config.get(key):
            bsens = await binary_sensor.new_binary_sensor(conf)
            cg.add(getattr(var, setter)(bsens))


_ACTION_SCHEMA = automation.maybe_simple_id(
    {
        cv.GenerateID(): cv.use_id(RVHeadingComponent),
    }
)


@automation.register_action(
    "rv_heading.on_level_calibrated",
    OnLevelCalibratedAction,
    _ACTION_SCHEMA,
    synchronous=True,
)
async def on_level_calibrated_to_code(config, action_id, template_arg, args):
    parent = await cg.get_variable(config[CONF_ID])
    return cg.new_Pvariable(action_id, template_arg, parent)


@automation.register_action(
    "rv_heading.clear",
    ClearHeadingAction,
    _ACTION_SCHEMA,
    synchronous=True,
)
async def clear_heading_to_code(config, action_id, template_arg, args):
    parent = await cg.get_variable(config[CONF_ID])
    return cg.new_Pvariable(action_id, template_arg, parent)
