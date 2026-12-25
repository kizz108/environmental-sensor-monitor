# EFR32MG21 sensor firmware

The firmware samples a DHT20 and a BME280 on independent, non-blocking timers. The DHT20 supplies temperature and relative humidity. The BME280 uses its own temperature reading only to compensate pressure.

## Hardware setup

Use a BRD4001A mainboard with a BRD4180B radio board. Connect both sensors to 3.3 V (VMCU, EXP2) and ground (EXP1). The DHT20 uses I²C address `0x38`. The BME280 requires four-wire SPI with exposed CSB and SDO pins.

| Sensor | Signal | MCU pin | Connection |
| --- | --- | --- | --- |
| DHT20 | SCL | PB00 | I²C0 clock |
| DHT20 | SDA | PB01 | I²C0 data |
| BME280 | SCK | PC02 | EXP8, shared LCD clock |
| BME280 | SDI / SDA | PC00 | EXP4, shared MOSI |
| BME280 | SDO | PC01 | EXP6 / P3, MISO |
| BME280 | CSB | PD03 | EXP13, active low |

**Disable VCOM hardware handshake** in the kit’s Admin Console before using the sensors. PC01 doubles as VCOM RTS and BME280 MISO.

```text
serial vcom config handshake disable
```

PD03 also drives LED1. Leave LED1 under the sensor driver’s control and add a 10 kΩ pull-up from CSB to VMCU if the module lacks one. The LCD uses PC03 as its active-high chip select. The driver restores the LCD bus configuration after each BME280 transfer.

## Build and run

1. Install Simplicity Studio 5, Simplicity SDK 2024.6.2, and GNU Arm GCC 12.2.1.
2. Import this directory as an existing project. Use a separate workspace if another project named `cuoiky` is already open.
3. Clean and build with `GNU ARM v12.2.1 - Default`, then flash `cuoiky.hex` to the board.
4. Check the LCD for readings, sensor status, and sample counts. Open VCOM at 115200 baud, 8N1, without flow control to inspect [UART telemetry](UART_PROTOCOL.md).

Sampling defaults to 2,000 ms and BLE advertising to 1,000 ms. Both settings are configurable over UART and reset on reboot.

## BLE advertisements

Scan for `DHT20+BME280`. Manufacturer-specific data starts with company ID `0x02FF`, followed by eight bytes of packed decimal digits. Each letter in the layout below represents one hexadecimal nibble.

| Bytes | Layout | Decoding |
| --- | --- | --- |
| 0–1 | `Attt` or `Cttt` | Temperature in tenths of °C. A is positive or zero, C is negative. |
| 2–3 | `Bhhh` | Relative humidity in tenths of a percent. `BFFF` with valid temperature means 100% RH. |
| 4–7 | `CppppppF` | Six pressure digits in Pa. Divide by 100 for hPa. |

For example, `A2 53 B6 01 C1 01 06 3F` represents **25.3 °C, 60.1% RH, and 1010.63 hPa**. The encoder truncates hundredths for temperature and humidity. `AFFF BFFF` marks an invalid DHT20 reading and `CFFFFFFF` marks unavailable pressure.

## Source layout

- [app.c](app.c) schedules measurements and coordinates display and radio updates.
- [DHT20/](DHT20/) and [BME280/](BME280/) contain the sensor drivers.
- [LCD/](LCD/), [BLE/](BLE/), and [UART/](UART/) handle display, advertising, and serial communication.
- [config/](config/) and [autogen/](autogen/) contain SDK configuration and generated code.
