import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import light
from esphome.const import CONF_OUTPUT_ID, CONF_DEFAULT_TRANSITION_LENGTH, CONF_GAMMA_CORRECT

from . import quntis_light_ns, QuntisLight

CONF_CE_PIN = "ce_pin"
CONF_CS_PIN = "cs_pin"
CONF_SPI_CLK_PIN = "spi_clk_pin"
CONF_SPI_MOSI_PIN = "spi_mosi_pin"
CONF_SPI_MISO_PIN = "spi_miso_pin"
CONF_DEVICE_ADDRESS = "device_address"
CONF_DEVICE_PAYLOAD = "device_payload"
CONF_BRIGHTNESS_STEPS = "brightness_steps"
CONF_COLOR_TEMP_STEPS = "color_temp_steps"
CONF_MIN_MIREDS = "min_mireds"
CONF_MAX_MIREDS = "max_mireds"
CONF_STEP_DELAY = "step_delay"
CONF_RAW_COMMANDS = "raw_commands"

# Order must match the QuntisRawCommand enum in quntis_control.h
RAW_COMMANDS = {
    "on_off": 0,
    "brighter": 1,
    "dimmer": 2,
    "cooler": 3,
    "warmer": 4,
}


def raw_packet(value):
    """One captured packet as hex bytes, e.g. "31 30 C6 51 2F B0 ..." (sniffer 'Raw' line)."""
    value = cv.string_strict(value)
    parts = value.replace(",", " ").split()
    try:
        data = [int(p.removeprefix("0x").removeprefix("0X"), 16) for p in parts]
    except ValueError as err:
        raise cv.Invalid(f"Raw packet must be space-separated hex bytes, got '{value}'") from err
    if not 1 <= len(data) <= 32:
        raise cv.Invalid(f"Raw packet must have 1-32 bytes, got {len(data)}")
    if any(b > 0xFF for b in data):
        raise cv.Invalid(f"Raw packet contains a value larger than 0xFF: '{value}'")
    return data


def raw_burst(value):
    """One button press: a list of packets, sent in order."""
    if not isinstance(value, list):
        raise cv.Invalid("Each burst must be a list of raw packets (one press of the button)")
    if not value:
        raise cv.Invalid("A burst needs at least one packet")
    return [raw_packet(v) for v in value]


RAW_COMMANDS_SCHEMA = cv.Schema(
    {
        # Each command is a list of bursts; bursts are used in rotation.
        cv.Required(name): cv.All(cv.ensure_list(raw_burst), cv.Length(min=1, max=255))
        for name in RAW_COMMANDS
    }
)


def _require_address_or_raw(config):
    if CONF_DEVICE_ADDRESS not in config and CONF_RAW_COMMANDS not in config:
        raise cv.Invalid(f"Either '{CONF_DEVICE_ADDRESS}' or '{CONF_RAW_COMMANDS}' is required")
    return config


CONFIG_SCHEMA = cv.All(
    light.LIGHT_SCHEMA.extend(
        {
            # esphome
            cv.GenerateID(CONF_OUTPUT_ID): cv.declare_id(QuntisLight),
            cv.Optional(CONF_DEFAULT_TRANSITION_LENGTH, default="0s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_GAMMA_CORRECT, default=1.0): cv.positive_float,
            
            # ESP32 SPI pins
            cv.Required(CONF_CE_PIN): cv.int_range(min=0, max=48),
            cv.Required(CONF_CS_PIN): cv.int_range(min=0, max=48),
            cv.Required(CONF_SPI_CLK_PIN): cv.int_range(min=0, max=48),
            cv.Required(CONF_SPI_MOSI_PIN): cv.int_range(min=0, max=48),
            cv.Required(CONF_SPI_MISO_PIN): cv.int_range(min=0, max=48),

            # Light parameters
            cv.Optional(CONF_BRIGHTNESS_STEPS, default=75): cv.int_range(min=1, max=255),
            cv.Optional(CONF_COLOR_TEMP_STEPS, default=30): cv.int_range(min=1, max=255),
            cv.Optional(CONF_MIN_MIREDS, default=153): cv.int_range(min=1, max=1000),
            cv.Optional(CONF_MAX_MIREDS, default=500): cv.int_range(min=1, max=1000),
            cv.Optional(CONF_STEP_DELAY, default="50ms"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_DEVICE_PAYLOAD, default=[0x00, 0x76, 0x9A, 0x31]): cv.All(
                cv.ensure_list(cv.hex_uint8_t), 
                cv.Length(min=4, max=4)
            ),
            # PRO+ remotes: the sniffed address, payloads are generated.
            cv.Optional(CONF_DEVICE_ADDRESS): cv.All(
                cv.ensure_list(cv.hex_uint8_t),
                cv.Length(min=5, max=5)
            ),
            # Other remotes: captured packets replayed byte-for-byte.
            cv.Optional(CONF_RAW_COMMANDS): RAW_COMMANDS_SCHEMA,
        }
    )
    .extend(cv.COMPONENT_SCHEMA),
    _require_address_or_raw,
)


async def to_code(config):
    # This links to the patched RF24 library which supports the XN297 chip used in the Quntis remote
    # (enabling access to the private write_register function), see original README for details.
    cg.add_library("https://github.com/bluemaex/RF24-patched-xn297#1911565bfd8f8e12df2b24b313db24eae8e5c2a1", None)

    # ESPHome 2026.2+
    cg.add_library("SPI", None)
    
    var = cg.new_Pvariable(config[CONF_OUTPUT_ID])
    await cg.register_component(var, config)
    await light.register_light(var, config)

    cg.add(var.set_ce_pin(config[CONF_CE_PIN]))
    cg.add(var.set_cs_pin(config[CONF_CS_PIN]))
    cg.add(var.set_spi_clk_pin(config[CONF_SPI_CLK_PIN]))
    cg.add(var.set_spi_mosi_pin(config[CONF_SPI_MOSI_PIN]))
    cg.add(var.set_spi_miso_pin(config[CONF_SPI_MISO_PIN]))

    if CONF_DEVICE_ADDRESS in config:
        cg.add(var.set_device_address(config[CONF_DEVICE_ADDRESS]))

    if CONF_RAW_COMMANDS in config:
        for name, cmd in RAW_COMMANDS.items():
            for burst_index, burst in enumerate(config[CONF_RAW_COMMANDS][name]):
                for packet in burst:
                    cg.add(var.add_raw_packet(cmd, burst_index, packet))

    payload = config[CONF_DEVICE_PAYLOAD]
    cg.add(var.set_device_payload(payload))

    cg.add(var.set_brightness_steps(config[CONF_BRIGHTNESS_STEPS]))
    cg.add(var.set_color_temp_steps(config[CONF_COLOR_TEMP_STEPS]))
    cg.add(var.set_min_mireds(config[CONF_MIN_MIREDS]))
    cg.add(var.set_max_mireds(config[CONF_MAX_MIREDS]))
    cg.add(var.set_step_delay(config[CONF_STEP_DELAY].total_milliseconds))
