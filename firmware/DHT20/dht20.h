#ifndef LAB2_DHT20_H
#define LAB2_DHT20_H

#include <stdbool.h>
#include <stdint.h>

/* 7-bit address; i2c.c performs the left shift. */
#define DHT20_I2C_ADDRESS 0x38u

typedef struct {
    uint32_t raw_temperature;
    uint32_t raw_humidity;
    float temperature_c;
    float humidity_rh;
} dht20_data_t;

typedef enum {
    DHT20_OK,
    DHT20_I2C_ERROR,
    DHT20_NOT_READY,
    DHT20_BUSY,
    DHT20_CRC_ERROR,
    DHT20_INVALID_ARGUMENT
} dht20_result_t;

typedef struct {
    int i2c_result;
    uint8_t status;
    uint8_t received_crc;
    uint8_t calculated_crc;
} dht20_diagnostics_t;

/* Non-blocking measurement sequence used by app.c:
 * wait >=100 ms after power-on, check_ready(), wait >=10 ms,
 * start_measurement(), wait >=80 ms, read_measurement().
 * If BUSY, retry the read later with a bounded timeout in the application.
 * I2C transactions themselves are polled and bounded by I2CSPM.
 */
dht20_result_t dht20_check_ready(void);
dht20_result_t dht20_start_measurement(void);
dht20_result_t dht20_read_measurement(dht20_data_t *sample);
const dht20_diagnostics_t *dht20_get_diagnostics(void);

/* Call after sl_system_init() initializes I2CSPM and Sleep Timer.
 * Returns false if I2C fails, busy persists, or calibration/OTP status is bad.
 * Does not attempt undocumented calibration-register recovery.
 */
bool dht20_init(void);

/* One measurement supplies BOTH temperature and humidity.
 * Blocking: waits 80 ms, then polls every 10 ms up to 200 ms total.
 * Validates status and CRC; output is unchanged on failure.
 * Call from main/task context, never from an ISR.
 */
bool dht20_read(dht20_data_t *sample);

#endif

