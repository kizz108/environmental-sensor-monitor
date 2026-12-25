#include "dht20.h"
#include "i2c.h"
#include "sl_sleeptimer.h"
#include <stddef.h>

#define DHT20_STATUS_BUSY        0x80u
#define DHT20_STATUS_READY       0x18u
#define DHT20_POWER_ON_DELAY_MS  100u
#define DHT20_MEASURE_DELAY_MS   80u
#define DHT20_POLL_DELAY_MS      10u
#define DHT20_TIMEOUT_MS         200u

static dht20_diagnostics_t diagnostics;

/* CRC-8: polynomial 0x31, initial value 0xFF, no reflection/XOR-out. */
static uint8_t crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0xFFu;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8u; ++bit) {
            if ((crc & 0x80u) != 0u) {
                crc = (uint8_t)((crc << 1) ^ 0x31u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

const dht20_diagnostics_t *dht20_get_diagnostics(void)
{
    return &diagnostics;
}

dht20_result_t dht20_check_ready(void)
{
    uint8_t status;
    /* 7-bit 0x38 plus the read bit produces address byte 0x71 on the bus.
     * It is a plain read, not a write to register 0x71.
     */
    diagnostics.i2c_result = i2c_read(DHT20_I2C_ADDRESS, &status, 1u);
    if (diagnostics.i2c_result != i2cTransferDone) {
        return DHT20_I2C_ERROR;
    }
    diagnostics.status = status;
    if ((status & DHT20_STATUS_BUSY) != 0u) {
        return DHT20_BUSY;
    }
    return (status & DHT20_STATUS_READY) == DHT20_STATUS_READY
           ? DHT20_OK : DHT20_NOT_READY;
}

dht20_result_t dht20_start_measurement(void)
{
    const uint8_t command[3] = {0xACu, 0x33u, 0x00u};
    diagnostics.i2c_result = i2c_write(DHT20_I2C_ADDRESS, command, sizeof(command));
    return diagnostics.i2c_result == i2cTransferDone ? DHT20_OK : DHT20_I2C_ERROR;
}

dht20_result_t dht20_read_measurement(dht20_data_t *sample)
{
    uint8_t frame[7];
    if (sample == NULL) {
        return DHT20_INVALID_ARGUMENT;
    }
    diagnostics.i2c_result = i2c_read(DHT20_I2C_ADDRESS, frame, sizeof(frame));
    if (diagnostics.i2c_result != i2cTransferDone) {
        return DHT20_I2C_ERROR;
    }
    diagnostics.status = frame[0];
    if ((frame[0] & DHT20_STATUS_BUSY) != 0u) {
        return DHT20_BUSY;
    }
    if ((frame[0] & DHT20_STATUS_READY) != DHT20_STATUS_READY) {
        return DHT20_NOT_READY;
    }
    diagnostics.received_crc = frame[6];
    diagnostics.calculated_crc = crc8(frame, 6u);
    if (diagnostics.calculated_crc != diagnostics.received_crc) {
        return DHT20_CRC_ERROR;
    }

    dht20_data_t result;
    result.raw_humidity = ((uint32_t)frame[1] << 12)
                        | ((uint32_t)frame[2] << 4)
                        | ((uint32_t)frame[3] >> 4);
    result.raw_temperature = ((uint32_t)(frame[3] & 0x0Fu) << 16)
                           | ((uint32_t)frame[4] << 8)
                           | (uint32_t)frame[5];
    result.humidity_rh = (float)result.raw_humidity * 100.0f / 1048576.0f;
    result.temperature_c = (float)result.raw_temperature * 200.0f
                         / 1048576.0f - 50.0f;
    *sample = result;
    return DHT20_OK;
}

/* Blocking convenience API retained for bare-metal callers. The Bluetooth
 * application uses the split API above so conversion waits do not stall it.
 */
bool dht20_init(void)
{
    sl_sleeptimer_delay_millisecond(DHT20_POWER_ON_DELAY_MS);
    for (uint16_t waited = 0u; waited <= DHT20_TIMEOUT_MS;
         waited += DHT20_POLL_DELAY_MS) {
        dht20_result_t result = dht20_check_ready();
        if (result != DHT20_BUSY) {
            if (result == DHT20_OK) {
                sl_sleeptimer_delay_millisecond(DHT20_POLL_DELAY_MS);
            }
            return result == DHT20_OK;
        }
        if (waited == DHT20_TIMEOUT_MS) {
            break;
        }
        sl_sleeptimer_delay_millisecond(DHT20_POLL_DELAY_MS);
    }
    return false;
}

bool dht20_read(dht20_data_t *sample)
{
    if (sample == NULL || dht20_start_measurement() != DHT20_OK) {
        return false;
    }
    sl_sleeptimer_delay_millisecond(DHT20_MEASURE_DELAY_MS);
    for (uint16_t waited = DHT20_MEASURE_DELAY_MS;
         waited <= DHT20_TIMEOUT_MS; waited += DHT20_POLL_DELAY_MS) {
        dht20_result_t result = dht20_read_measurement(sample);
        if (result != DHT20_BUSY) {
            return result == DHT20_OK;
        }
        if (waited == DHT20_TIMEOUT_MS) {
            break;
        }
        sl_sleeptimer_delay_millisecond(DHT20_POLL_DELAY_MS);
    }
    return false;
}
