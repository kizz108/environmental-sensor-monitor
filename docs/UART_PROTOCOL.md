# UART protocol

The EFR32MG21 and the Windows application exchange ASCII frames over the kit’s virtual COM port. Use **115200 baud, 8 data bits, no parity, 1 stop bit, and no flow control**. Disable the [board-controller handshake](readme.md#hardware-setup) because the BME280 uses the RTS pin for SPI.

## Frame format

```text
$<body>*<CRC>\r\n
```

Compute CRC-16/CCITT-FALSE over the ASCII body only, excluding `$`, `*`, and the line ending. Use polynomial `0x1021`, initial value `0xFFFF`, no reflection, and no final XOR. Encode the result as four uppercase hexadecimal digits. The check value for `123456789` is `29B1`.

Enter only the body in the Windows app’s command box. A raw serial client must send the full frame with CR and LF bytes.

## Example exchange

The host reads the current settings, then changes sampling to 5 seconds and BLE advertising to 500 ms. Direction labels are for illustration. Each frame ends with CRLF.

```text
PC  → MCU   $GET_CFG*FA22
MCU → PC    $CFG,2000,1000*F505
PC  → MCU   $SET_CFG,5000,500*AF69
MCU → PC    $ACK,SET_CFG,5000,500*FA69
MCU → PC    $CFG,5000,500*8469
MCU → PC    $PERIOD,5000*CEF0
```

## Commands

All intervals are decimal integers in milliseconds. Settings are held in RAM and return to their defaults on reset.

| Parameter | Range | Default |
| --- | --- | --- |
| `sample_ms` | 100–600000 | 2000 |
| `adv_ms` | 20–10240 in steps of 5 | 1000 |

| Host command body | MCU response bodies, in order |
| --- | --- |
| `GET_CFG` | `CFG,<sample_ms>,<adv_ms>` |
| `SET_CFG,<sample_ms>,<adv_ms>` | `ACK,SET_CFG,<sample_ms>,<adv_ms>`, then `CFG` and `PERIOD` reports |
| `GET_PERIOD` | `PERIOD,<sample_ms>` |
| `SET_PERIOD,<sample_ms>` | `ACK,SET_PERIOD,<sample_ms>`, then `PERIOD` and `CFG` reports |
| `PING` | `PONG`, then a `PERIOD` report |

The MCU sends `PERIOD` and `CFG` at startup, then sends `PERIOD` every second as a heartbeat. A heartbeat can arrive between command responses.

## Telemetry

```text
$DATA,25.34,60.12,1010.63*A889
```

The fields are temperature in °C, relative humidity in percent, and pressure in hPa. The MCU emits a record after a successful pressure conversion if the latest valid DHT20 reading is at most `sample_ms + 250` ms old. The two sensors sample independently.

The Windows app accepts only validated `DATA` frames for SQLite storage. The same stream also carries unchecksummed diagnostic lines. Failed measurements leave the affected fields empty.

```text
$DHT20,<temp_C>,<rh_percent>,<sample_ms>,<count>,<status>
$BME280,<pressure_Pa>,<sample_ms>,<count>,<status>
```

**Pressure units differ.** A diagnostic value of `101063` Pa corresponds to `1010.63` hPa in a `DATA` frame.

## Errors and recovery

| Error body | Meaning |
| --- | --- |
| `ERR,FRAME,CRC_OR_FORMAT` | Invalid checksum or frame syntax |
| `ERR,FRAME,OVERFLOW_OR_BINARY` | Oversized frame or binary input |
| `ERR,FRAME,TIMEOUT` | Incomplete frame after one second of silence |
| `ERR,COMMAND,UNKNOWN` | Unsupported command |
| `ERR,SET_PERIOD,RANGE_100_600000` | Invalid sampling period |
| `ERR,SET_CFG,RANGE_OR_FORMAT` | Invalid field, range, or advertising step |
| `ERR,SET_CFG,APPLY_FAILED` | Firmware could not apply the requested settings |

Receivers resynchronize at the next `$`. The Windows app allows five seconds for configuration confirmation and closes the session after six seconds without a CRC-valid frame. Check the port and cable, reconnect, and send `GET_CFG` to verify the active settings.

See [sensor_uart.c](UART/sensor_uart.c) for command handling and [uart_frame.h](UART/uart_frame.h) for framing and CRC.
