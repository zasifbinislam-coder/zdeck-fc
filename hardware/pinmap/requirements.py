"""What the board needs, in one place. The solver finds pins; check.py verifies them."""

MCU_XML = "STM32H743ZITx.xml"          # LQFP144: the same chip and package as the Nucleo-H743ZI

# pins that are not ours to move: debug, crystal, USB
FIXED = {
    "PA13": ("swd", "DEBUG_JTMS-SWDIO"),
    "PA14": ("swd", "DEBUG_JTCK-SWCLK"),
    "PH0":  ("hse", "RCC_OSC_IN"),
    "PH1":  ("hse", "RCC_OSC_OUT"),
    "PA11": ("usb.dm", "USB_OTG_FS_DM"),
    "PA12": ("usb.dp", "USB_OTG_FS_DP"),
    "PA9":  ("usb.vbus", "USB_OTG_FS_VBUS"),
}

# never assign: RTC/backup domain pins are weak drivers; PB3 keeps SWO available for the debugger
# PA15 / PB4 come out of reset as JTAG pins with pull-ups: a motor output there would twitch at boot
AVOID = {"PC13", "PC14", "PC15", "PB3", "PA15", "PB4"}

# SPI6 runs on BDMA (SRAM4 only): keep sensors off it
DMA_SPI = {6}

SPI_ROLES = {"sck": "SPI{n}_SCK", "miso": "SPI{n}_MISO", "mosi": "SPI{n}_MOSI"}
UART_ROLES = {"tx": "{n}_TX", "rx": "{n}_RX"}
UARTS = ["USART1", "USART2", "USART3", "USART6", "UART4", "UART5", "UART7", "UART8"]


def gpio(name):
    return {"name": name, "kind": "gpio"}


def adc(name):
    return {"name": name, "kind": "adc"}


FUNCTIONS = [
    # --- three IMUs on three separate SPI buses (HARDWARE_SPEC B7), baro + FRAM on a fourth
    {"name": "imu1", "kind": "periph", "family": "SPI", "from": [1, 2, 3, 4, 5], "roles": SPI_ROLES},
    {"name": "imu2", "kind": "periph", "family": "SPI", "from": [1, 2, 3, 4, 5], "roles": SPI_ROLES},
    {"name": "imu3", "kind": "periph", "family": "SPI", "from": [1, 2, 3, 4, 5], "roles": SPI_ROLES},
    {"name": "sens", "kind": "periph", "family": "SPI", "from": [1, 2, 3, 4, 5], "roles": SPI_ROLES},
    gpio("imu1_cs"), gpio("imu1_int"),
    gpio("imu2_acc_cs"), gpio("imu2_gyr_cs"), gpio("imu2_acc_int"), gpio("imu2_gyr_int"),
    gpio("imu3_cs"), gpio("imu3_int"),
    gpio("baro1_cs"), gpio("baro2_cs"), gpio("fram_cs"),

    # --- microSD, 4 bit
    {"name": "sd", "kind": "periph", "family": "SDMMC", "from": ["SDMMC1"],
     "roles": {"ck": "{n}_CK", "cmd": "{n}_CMD", "d0": "{n}_D0", "d1": "{n}_D1", "d2": "{n}_D2", "d3": "{n}_D3"}},
    gpio("sd_detect"),

    # --- serial ports
    {"name": "gnss1", "kind": "periph", "family": "U", "from": UARTS, "roles": UART_ROLES},
    {"name": "gnss2", "kind": "periph", "family": "U", "from": UARTS, "roles": UART_ROLES},
    {"name": "rc", "kind": "periph", "family": "U", "from": UARTS, "roles": UART_ROLES},
    {"name": "telem", "kind": "periph", "family": "U", "from": UARTS, "roles": UART_ROLES},
    {"name": "radar", "kind": "periph", "family": "U", "from": UARTS, "roles": UART_ROLES},
    {"name": "obstacle", "kind": "periph", "family": "U", "from": UARTS, "roles": UART_ROLES},
    {"name": "esc_tel", "kind": "periph", "family": "U", "from": UARTS, "roles": {"rx": "{n}_RX"}},

    # --- CAN FD x2, I2C x2
    {"name": "can1", "kind": "periph", "family": "FDCAN", "from": [1, 2], "roles": {"tx": "FDCAN{n}_TX", "rx": "FDCAN{n}_RX"}},
    {"name": "can2", "kind": "periph", "family": "FDCAN", "from": [1, 2], "roles": {"tx": "FDCAN{n}_TX", "rx": "FDCAN{n}_RX"}},
    {"name": "i2c1", "kind": "periph", "family": "I2C", "from": [1, 2, 3, 4], "roles": {"scl": "I2C{n}_SCL", "sda": "I2C{n}_SDA"}},
    {"name": "i2c2", "kind": "periph", "family": "I2C", "from": [1, 2, 3, 4], "roles": {"scl": "I2C{n}_SCL", "sda": "I2C{n}_SDA"}},

    # --- 8 motor outputs on two timers (DShot by timer DMA burst), pump, flow meters, buzzer, heater
    {"name": "motors_a", "kind": "timer4", "from": [1, 3, 4, 5, 8]},
    {"name": "motors_b", "kind": "timer4", "from": [1, 3, 4, 5, 8]},
    {"name": "pump_pwm", "kind": "timer_ch", "from": [9, 12, 13, 14, 15, 16, 17], "exclusive": False},
    {"name": "flow1", "kind": "timer_ch", "from": [9, 12, 13, 14, 15, 16, 17], "exclusive": False},
    {"name": "flow2", "kind": "timer_ch", "from": [9, 12, 13, 14, 15, 16, 17], "exclusive": False},
    {"name": "buzzer", "kind": "timer_ch", "from": [9, 12, 13, 14, 15, 16, 17], "exclusive": False},
    {"name": "imu_heater", "kind": "timer_ch", "from": [9, 12, 13, 14, 15, 16, 17], "exclusive": False},

    # --- analog: two power bricks, rails, tank
    adc("battA_v"), adc("battA_i"), adc("battB_v"), adc("battB_i"),
    adc("rail_5v"), adc("rail_servo"), adc("tank_level"), adc("tank_pressure"),

    # --- payload drivers (pump / valve MOSFETs), status, interlocks, spare
    gpio("payload1"), gpio("payload2"), gpio("payload3"), gpio("payload4"),
    gpio("led_r"), gpio("led_g"), gpio("led_b"),
    gpio("safety_sw"), gpio("safety_led"),
    gpio("pwr_good_a"), gpio("pwr_good_b"), gpio("esc_pwr_en"),
    gpio("lid_sense"), gpio("tank_cap_sense"),
    gpio("spare1"), gpio("spare2"), gpio("spare3"), gpio("spare4"),
]
