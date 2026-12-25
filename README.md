# Environmental Sensor Monitor · EFR32xG21

An embedded monitor for temperature, relative humidity, and atmospheric pressure. The EFR32MG21 reads two sensors independently, displays live values on the kit’s memory LCD, and publishes readings over Bluetooth Low Energy and USB serial.

| Sensor | Measurement | Interface |
| --- | --- | --- |
| DHT20 | Temperature (°C) and relative humidity (% RH) | I²C |
| BME280 | Atmospheric pressure (hPa) | SPI shared with the LCD |

## Getting started

1. Connect the sensors to a BRD4001A mainboard with a BRD4180B radio board. Follow the [wiring and VCOM setup](firmware/readme.md#hardware-setup) before powering the sensors.
2. Import the [firmware project](firmware/) into Simplicity Studio 5 with Simplicity SDK 2024.6.2 and GNU Arm GCC 12.2.1. Clean, build, and flash the `cuoiky` project.
3. Check the LCD, scan for `DHT20+BME280` with a BLE scanner, or open the virtual COM port at **115200 baud, 8N1** with flow control disabled.

The default sampling period is 2 seconds. BLE advertisements repeat every second. Both intervals can be changed over [UART](firmware/UART_PROTOCOL.md) until the next reset.

## Working with the data

The LCD tracks each sensor separately, so a failed reading on one channel leaves the other available. BLE broadcasts carry [eight bytes of sensor data](firmware/readme.md#ble-advertisements). UART provides complete, CRC-checked records as well as individual sensor diagnostics.

The companion Windows application plots live readings, stores history in SQLite, exports CSV files, and optionally syncs records to Supabase. This repository currently contains the firmware. A serial terminal or BLE scanner is sufficient to inspect readings.
