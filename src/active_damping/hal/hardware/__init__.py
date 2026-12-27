"""Real hardware HAL implementations for Raspberry Pi 5 (RaceBox Mini S BLE + GPIO power)."""

from active_damping.hal.hardware.power_gpio import AlwaysOnPowerMonitor, GPIOPowerMonitor
from active_damping.hal.hardware.racebox_ble import (
    RACEBOX_DATA_CLASS,
    RACEBOX_DATA_ID,
    RACEBOX_DATA_LEN,
    RACEBOX_UART_RX_UUID,
    RACEBOX_UART_SERVICE_UUID,
    RACEBOX_UART_TX_UUID,
    RaceBoxMiniSProvider,
    RaceBoxSample,
    RaceBoxStreamParser,
    build_racebox_data_packet,
    ubx_checksum,
)

__all__ = [
    "AlwaysOnPowerMonitor",
    "GPIOPowerMonitor",
    "RACEBOX_DATA_CLASS",
    "RACEBOX_DATA_ID",
    "RACEBOX_DATA_LEN",
    "RACEBOX_UART_RX_UUID",
    "RACEBOX_UART_SERVICE_UUID",
    "RACEBOX_UART_TX_UUID",
    "RaceBoxMiniSProvider",
    "RaceBoxSample",
    "RaceBoxStreamParser",
    "build_racebox_data_packet",
    "ubx_checksum",
]
