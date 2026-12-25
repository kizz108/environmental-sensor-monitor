#ifndef SENSOR_UART_H
#define SENSOR_UART_H

#include <stdint.h>
#include "sl_status.h"

void sensor_uart_init(void);
void sensor_uart_process(void);
uint32_t sensor_uart_period_ms(void);
uint32_t sensor_uart_adv_ms(void);
/* Implemented by app.c: apply BLE timing before acknowledging the transaction. */
sl_status_t sensor_uart_apply_config(uint32_t sample_ms, uint32_t adv_ms);

// Legacy diagnostic CSV remains unchanged. Complete PC readings and commands
// use $<body>*<CRC16>\r\n; see UART_PROTOCOL.md.
sl_status_t sensor_uart_send_sample(int32_t temperature_centi,
                                    uint32_t humidity_centi,
                                    uint32_t period_ms,
                                    uint32_t sample_number);
// Empty temperature/humidity fields indicate an unavailable measurement.
sl_status_t sensor_uart_send_error(const char *reason, uint32_t period_ms,
                                   uint32_t last_sample_number);
sl_status_t sensor_uart_send_pressure(uint32_t pressure_pa, uint32_t period_ms,
                                      uint32_t sample_number, const char *status);
#endif
