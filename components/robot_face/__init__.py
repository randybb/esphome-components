import esphome.codegen as cg
from esphome.components import color, display
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@randybb"]
DEPENDENCIES = ["display"]

robot_face_ns = cg.esphome_ns.namespace("robot_face")
RobotFace = robot_face_ns.class_("RobotFace", cg.Component)

CONF_DISPLAY_ID = "display_id"
CONF_FOREGROUND = "foreground"
CONF_BACKGROUND = "background"
CONF_LOVE_COLOR = "love_color"
CONF_DEVIL_COLOR = "devil_color"
CONF_CENTER_X = "center_x"
CONF_EYES_Y = "eyes_y"
CONF_EYE_WIDTH = "eye_width"
CONF_EYE_HEIGHT = "eye_height"
CONF_EYE_RADIUS = "eye_radius"
CONF_EYE_SPACING = "eye_spacing"
CONF_GAZE_X = "gaze_x"
CONF_GAZE_Y = "gaze_y"
CONF_MOUTH_Y = "mouth_y"
CONF_MOUTH_WIDTH = "mouth_width"
CONF_FRAME_INTERVAL = "frame_interval"
CONF_AUTO_BLINK = "auto_blink"
CONF_IDLE = "idle"
CONF_SLEEP_AFTER = "sleep_after"

pixels = cv.int_range(min=1, max=1000)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(RobotFace),
        cv.Required(CONF_DISPLAY_ID): cv.use_id(display.Display),
        cv.Optional(CONF_FOREGROUND): cv.use_id(color.ColorStruct),
        cv.Optional(CONF_BACKGROUND): cv.use_id(color.ColorStruct),
        # heart eyes, foreground when not set
        cv.Optional(CONF_LOVE_COLOR): cv.use_id(color.ColorStruct),
        # devil eyes, foreground when not set
        cv.Optional(CONF_DEVIL_COLOR): cv.use_id(color.ColorStruct),
        # center of the face; center_x defaults to the middle of the display
        cv.Optional(CONF_CENTER_X): pixels,
        cv.Required(CONF_EYES_Y): pixels,
        cv.Optional(CONF_EYE_WIDTH, default=64): pixels,
        cv.Optional(CONF_EYE_HEIGHT, default=60): pixels,
        cv.Optional(CONF_EYE_RADIUS, default=16): pixels,
        cv.Optional(CONF_EYE_SPACING, default=60): pixels,
        # how far the eyes move off center when looking around
        cv.Optional(CONF_GAZE_X, default=30): cv.int_range(min=0, max=500),
        cv.Optional(CONF_GAZE_Y, default=12): cv.int_range(min=0, max=500),
        # no mouth is drawn without mouth_y
        cv.Optional(CONF_MOUTH_Y): pixels,
        cv.Optional(CONF_MOUTH_WIDTH, default=90): pixels,
        cv.Optional(
            CONF_FRAME_INTERVAL, default="33ms"
        ): cv.positive_time_period_milliseconds,
        cv.Optional(CONF_AUTO_BLINK, default=True): cv.boolean,
        cv.Optional(CONF_IDLE, default=True): cv.boolean,
        # eyes close after this long without a face call (look, set_mood, peek, ...); 0s = never
        cv.Optional(
            CONF_SLEEP_AFTER, default="0s"
        ): cv.positive_time_period_milliseconds,
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_display(await cg.get_variable(config[CONF_DISPLAY_ID])))
    if CONF_FOREGROUND in config:
        cg.add(var.set_foreground(await cg.get_variable(config[CONF_FOREGROUND])))
    if CONF_BACKGROUND in config:
        cg.add(var.set_background(await cg.get_variable(config[CONF_BACKGROUND])))
    if CONF_LOVE_COLOR in config:
        cg.add(var.set_love_color(await cg.get_variable(config[CONF_LOVE_COLOR])))
    if CONF_DEVIL_COLOR in config:
        cg.add(var.set_devil_color(await cg.get_variable(config[CONF_DEVIL_COLOR])))
    if CONF_CENTER_X in config:
        cg.add(var.set_center_x(config[CONF_CENTER_X]))
    cg.add(var.set_eyes_y(config[CONF_EYES_Y]))
    cg.add(
        var.set_eye_shape(
            config[CONF_EYE_WIDTH],
            config[CONF_EYE_HEIGHT],
            config[CONF_EYE_RADIUS],
            config[CONF_EYE_SPACING],
        )
    )
    cg.add(var.set_gaze_range(config[CONF_GAZE_X], config[CONF_GAZE_Y]))
    if CONF_MOUTH_Y in config:
        cg.add(var.set_mouth(config[CONF_MOUTH_Y], config[CONF_MOUTH_WIDTH]))
    cg.add(var.set_frame_interval(config[CONF_FRAME_INTERVAL]))
    cg.add(var.set_auto_blink(config[CONF_AUTO_BLINK]))
    cg.add(var.set_idle(config[CONF_IDLE]))
    cg.add(var.set_sleep_after(config[CONF_SLEEP_AFTER]))
