import esphome.codegen as cg
from esphome.components import audio, microphone, usb_host
import esphome.config_validation as cv
from esphome.const import CONF_ID

from . import cd_audio_ns

AUTO_LOAD = ["audio", "usb_host"]
DEPENDENCIES = ["usb_host", "esp32"]

CONF_USB_HOST_ID = "usb_host_id"

CdAudioMicrophone = cd_audio_ns.class_(
    "CdAudioMicrophone",
    cg.Component,
    microphone.Microphone,
)

CONFIG_SCHEMA = (
    microphone.MICROPHONE_SCHEMA.extend(audio.AUDIO_COMPONENT_SCHEMA)
    .extend(
        {
            cv.GenerateID(): cv.declare_id(CdAudioMicrophone),
            cv.GenerateID(CONF_USB_HOST_ID): cv.use_id(usb_host.USBHost),
            cv.Optional(audio.CONF_MIN_CHANNELS, default=2): cv.int_,
            cv.Optional(audio.CONF_MAX_CHANNELS, default=2): cv.int_,
            cv.Optional(audio.CONF_MIN_BITS_PER_SAMPLE, default=16): cv.int_,
            cv.Optional(audio.CONF_MAX_BITS_PER_SAMPLE, default=16): cv.int_,
            cv.Optional(audio.CONF_MIN_SAMPLE_RATE, default=44100): cv.int_,
            cv.Optional(audio.CONF_MAX_SAMPLE_RATE, default=44100): cv.int_,
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
)

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await microphone.register_microphone(var, config)
    host = await cg.get_variable(config[CONF_USB_HOST_ID])
    cg.add(var.set_usb_host(host))
