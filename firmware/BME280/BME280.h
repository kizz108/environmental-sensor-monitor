#ifndef BME280_H
#define BME280_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t raw_pressure;
  float pressure_pa;
} bme280_data_t;

typedef enum {
  BME280_OK,
  BME280_SPI_ERROR,
  BME280_NOT_READY,
  BME280_BUSY,
  BME280_BAD_ID,
  BME280_CALIBRATION_ERROR,
  BME280_INVALID_ARGUMENT
} bme280_result_t;

typedef struct {
  uint8_t chip_id;
  uint8_t status;
} bme280_diagnostics_t;

/* Call once after sl_system_init(), BEFORE LCD initialization, to deselect
 * BME280. Disable board-controller VCOM handshake so it ignores PC01/RTS.
 * Shared USART2: PC00 MOSI, PC02 SCK, PC01 MISO, PD03 CS (EXP13, active low).
 * PD03 is shared with LED1; do not drive LED1 separately while using BME280.
 * All driver/LCD calls must run in main context, never concurrently/in ISR.
 */
void bme280_bus_init(void);
/* Non-blocking conversion API: init, start, wait >=10 ms, read.
 * Retry BUSY later, with a bounded timeout in the application.
 * Temperature is measured internally ONLY for pressure compensation.
 */
bme280_result_t bme280_init(void);
bme280_result_t bme280_start_measurement(void);
bme280_result_t bme280_read_measurement(bme280_data_t *sample);
const bme280_diagnostics_t *bme280_get_diagnostics(void);
/* Blocking convenience wrapper, not used by the BLE application. */
bool bme280_read(bme280_data_t *sample);

#endif
