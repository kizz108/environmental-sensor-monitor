/***************************************************************************//**
 * @file
 * @brief Core application logic.
 *******************************************************************************
 * # License
 * <b>Copyright 2020 Silicon Laboratories Inc. www.silabs.com</b>
 *******************************************************************************
 *
 * SPDX-License-Identifier: Zlib
 *
 * The licensor of this software is Silicon Laboratories Inc.
 *
 * This software is provided 'as-is', without any express or implied
 * warranty. In no event will the authors be held liable for any damages
 * arising from the use of this software.
 *
 * Permission is granted to anyone to use this software for any purpose,
 * including commercial applications, and to alter it and redistribute it
 * freely, subject to the following restrictions:
 *
 * 1. The origin of this software must not be misrepresented; you must not
 *    claim that you wrote the original software. If you use this software
 *    in a product, an acknowledgment in the product documentation would be
 *    appreciated but is not required.
 * 2. Altered source versions must be plainly marked as such, and must not be
 *    misrepresented as being the original software.
 * 3. This notice may not be removed or altered from any source distribution.
 *
 ******************************************************************************/
/* DHT20 temperature/humidity + BME280 pressure on VCOM, LCD and BLE. */
#include "app.h"
#include "app_lcd.h"
#include "app_assert.h"
#include "app_log.h"
#include "app_timer.h"
#include "dht20.h"
#include "BME280.h"
#include "custom_adv.h"
#include "sensor_uart.h"
#include "sl_bluetooth.h"
#include "sl_iostream.h"
#include "sl_iostream_init_usart_instances.h"
#include "sl_sleeptimer.h"
#include <stddef.h>

#define SAMPLE_PERIOD_MS      sensor_uart_period_ms()
#define POWER_ON_DELAY_MS      100u
#define STATUS_SETTLE_MS        10u
#define MEASUREMENT_DELAY_MS    80u
#define BUSY_POLL_MS            10u
#define BUSY_TIMEOUT_MS        200u

typedef enum {
  SENSOR_CHECK,
  SENSOR_START,
  SENSOR_COLLECT
} sensor_state_t;

static app_timer_t sensor_timer;
static sensor_state_t sensor_state;
static bool sensor_step_pending;
static uint32_t measurement_start_tick;
static uint32_t status_start_tick;
static uint32_t sample_count;
static bool sensor_ready;
static CustomAdv_t advertising_data;
static uint8_t advertising_set_handle = 0xff;
static bool ble_connected;
static bool advertising_sample_valid;
static int32_t advertising_temperature;
static uint32_t advertising_humidity;
static uint32_t advertising_pressure;
static bool advertising_pressure_valid;
static app_timer_t pressure_timer;
static bool pressure_step_pending;
static bool pressure_ready;
static bool pressure_collect;
static uint32_t pressure_start_tick;
static uint32_t pressure_samples;
static uint32_t pressure_init_tick;
static bool pressure_init_waiting;

/* Timing changes take effect on advertiser restart, per the Bluetooth SDK.
   On failure, retain UART configuration and attempt to restore old advertising. */
sl_status_t sensor_uart_apply_config(uint32_t sample_ms, uint32_t adv_ms)
{
  (void)sample_ms;
  if (advertising_set_handle==0xff) return SL_STATUS_INVALID_PARAMETER;
  uint32_t old_adv=sensor_uart_adv_ms();
  if (old_adv!=adv_ms) {
    sl_status_t sc;
    if (!ble_connected) {
      sc=sl_bt_advertiser_stop(advertising_set_handle);
      if (sc!=SL_STATUS_OK) return sc;
    }
    uint32_t ticks=adv_ms*8u/5u;
    sc=sl_bt_advertiser_set_timing(advertising_set_handle,ticks,ticks,0,0);
    if (sc==SL_STATUS_OK && !ble_connected)
      sc=start_adv(&advertising_data,advertising_set_handle);
    if (sc!=SL_STATUS_OK) {
      uint32_t old_ticks=old_adv*8u/5u;
      sl_status_t rollback=sl_bt_advertiser_set_timing(advertising_set_handle,old_ticks,old_ticks,0,0);
      if (rollback==SL_STATUS_OK && !ble_connected)
        rollback=start_adv(&advertising_data,advertising_set_handle);
      if (rollback!=SL_STATUS_OK)
        app_log_error("BLE config rollback failed: 0x%04lx\r\n",(unsigned long)rollback);
      return sc;
    }
  }
  return SL_STATUS_OK;
}

static void publish_advertising_sample(void)
{
  // Never issue stack commands before system_boot; cache while connected.
  if (advertising_set_handle == 0xff || ble_connected) return;
  set_adv_pressure(&advertising_data, advertising_pressure, advertising_pressure_valid);
  sl_status_t sc = update_adv_data(&advertising_data, advertising_set_handle,
                                  advertising_temperature, advertising_humidity,
                                  advertising_sample_valid);
  if (sc != SL_STATUS_OK) {
    app_log_error("BLE advertising update failed: 0x%04lx\r\n", (unsigned long)sc);
  }
}

static void sensor_timer_cb(app_timer_t *timer, void *data)
{
  (void)timer;
  (void)data;
  sensor_step_pending = true;
}

static void schedule_sensor(sensor_state_t state, uint32_t delay_ms)
{
  sensor_state = state;
  sl_status_t sc = app_timer_start(&sensor_timer, delay_ms,
                                  sensor_timer_cb, NULL, false);
  app_assert_status(sc);
}

static bool timed_out(uint32_t start_tick)
{
  return (uint32_t)(sl_sleeptimer_get_tick_count() - start_tick)
         >= sl_sleeptimer_ms_to_tick(BUSY_TIMEOUT_MS);
}

static void report_sensor_error(dht20_result_t result)
{
  const dht20_diagnostics_t *diag = dht20_get_diagnostics();
  switch (result) {
    case DHT20_I2C_ERROR:
      app_log_error("DHT20 I2C error=%d (NACK=-1, bus=-2, poll timeout=1). "
                    "Check 5V/GND, SCL=PB00, SDA=PB01, address=0x38.\r\n",
                    diag->i2c_result);
      break;
    case DHT20_NOT_READY:
      app_log_error("DHT20 not calibrated/ready: status=0x%02X. "
                    "Power-cycle the sensor and check its supply.\r\n",
                    (unsigned int)diag->status);
      break;
    case DHT20_BUSY:
      app_log_error("DHT20 busy timeout (>=%u ms): status=0x%02X.\r\n",
                    BUSY_TIMEOUT_MS, (unsigned int)diag->status);
      break;
    case DHT20_CRC_ERROR:
      app_log_error("DHT20 CRC error: received=0x%02X calculated=0x%02X.\r\n",
                    (unsigned int)diag->received_crc,
                    (unsigned int)diag->calculated_crc);
      break;
    default:
      app_log_error("DHT20 driver error=%d.\r\n", (int)result);
      break;
  }
  const char *lcd_status;
  const char *uart_reason;
  switch (result) {
    case DHT20_I2C_ERROR:
      lcd_status = "I2C error";
      uart_reason = "I2C_ERROR";
      break;
    case DHT20_NOT_READY:
      lcd_status = "Not ready";
      uart_reason = "NOT_READY";
      break;
    case DHT20_BUSY:
      lcd_status = "Busy timeout";
      uart_reason = "BUSY_TIMEOUT";
      break;
    case DHT20_CRC_ERROR:
      lcd_status = "CRC error";
      uart_reason = "CRC_ERROR";
      break;
    default:
      lcd_status = "Driver error";
      uart_reason = "DRIVER_ERROR";
      break;
  }
  sl_status_t uart_status = sensor_uart_send_error(uart_reason,
                                                   SAMPLE_PERIOD_MS,
                                                   sample_count);
  if (uart_status != SL_STATUS_OK) {
    app_log_error("UART sensor frame failed: 0x%04lx\r\n",
                  (unsigned long)uart_status);
  }
  advertising_sample_valid = false;
  publish_advertising_sample();
  memlcd_app_show_status(lcd_status, SAMPLE_PERIOD_MS);
  sensor_ready = false;
  status_start_tick = 0u;
  schedule_sensor(SENSOR_CHECK, SAMPLE_PERIOD_MS);
}

static void log_sample(const dht20_data_t *sample)
{
  // Integer formatting also works with newlib-nano without printf float support.
  float temperature = sample->temperature_c * 100.0f;
  int32_t t_centi = (int32_t)(temperature + (temperature < 0.0f ? -0.5f : 0.5f));
  uint32_t t_magnitude = (uint32_t)(t_centi < 0 ? -t_centi : t_centi);
  uint32_t rh_centi = (uint32_t)(sample->humidity_rh * 100.0f + 0.5f);

  ++sample_count;
  app_log_info("DHT20 #%lu: Temperature=%s%lu.%02lu C, Humidity=%lu.%02lu %%RH\r\n",
               (unsigned long)sample_count,
               t_centi < 0 ? "-" : "",
               (unsigned long)(t_magnitude / 100u),
               (unsigned long)(t_magnitude % 100u),
               (unsigned long)(rh_centi / 100u),
               (unsigned long)(rh_centi % 100u));
  sl_status_t uart_status = sensor_uart_send_sample(t_centi, rh_centi,
                                                    SAMPLE_PERIOD_MS,
                                                    sample_count);
  if (uart_status != SL_STATUS_OK) {
    app_log_error("UART sensor frame failed: 0x%04lx\r\n",
                  (unsigned long)uart_status);
  }
  advertising_temperature = t_centi;
  advertising_humidity = rh_centi;
  advertising_sample_valid = true;
  publish_advertising_sample();
  memlcd_app_show_sample(t_centi, rh_centi, sample_count, SAMPLE_PERIOD_MS);
}

/* Independent timer/state keeps DHT20 running if BME280 is absent or busy. */
static void pressure_timer_cb(app_timer_t *timer, void *data)
{
  (void)timer;
  (void)data;
  pressure_step_pending = true;
}

static void schedule_pressure(uint32_t delay_ms)
{
  sl_status_t sc = app_timer_start(&pressure_timer, delay_ms,
                                  pressure_timer_cb, NULL, false);
  app_assert_status(sc);
}

static void pressure_error(bme280_result_t result)
{
  const char *reason;
  switch (result) {
    case BME280_SPI_ERROR: reason = "SPI_ERROR"; break;
    case BME280_BAD_ID: reason = "BAD_ID"; break;
    case BME280_BUSY: reason = "BUSY_TIMEOUT"; break;
    case BME280_CALIBRATION_ERROR: reason = "BAD_CALIB"; break;
    default: reason = "NOT_READY"; break;
  }
  const bme280_diagnostics_t *diag = bme280_get_diagnostics();
  app_log_error("BME280 %s: id=0x%02X status=0x%02X\r\n", reason,
                (unsigned)diag->chip_id, (unsigned)diag->status);
  sl_status_t sc = sensor_uart_send_pressure(UINT32_MAX, SAMPLE_PERIOD_MS,
                                             pressure_samples, reason);
  if (sc != SL_STATUS_OK) app_log_error("BME280 UART error: 0x%04lx\r\n", (unsigned long)sc);
  advertising_pressure_valid = false;
  publish_advertising_sample();
  memlcd_app_show_pressure(0, false, reason, pressure_samples, SAMPLE_PERIOD_MS);
  pressure_ready = false;
  pressure_collect = false;
  pressure_init_waiting = false;
  schedule_pressure(SAMPLE_PERIOD_MS);
}

static void process_pressure(void)
{
  if (!pressure_step_pending) return;
  pressure_step_pending = false;
  bme280_result_t result;
  if (!pressure_ready) {
    if (!pressure_init_waiting) {
      pressure_init_tick = sl_sleeptimer_get_tick_count();
      pressure_init_waiting = true;
    }
    result = bme280_init();
    if (result == BME280_BUSY && !timed_out(pressure_init_tick)) {
      schedule_pressure(BUSY_POLL_MS);
      return;
    }
    if (result != BME280_OK) { pressure_error(result); return; }
    pressure_ready = true;
    pressure_init_waiting = false;
    app_log_info("BME280 ready: SPI USART2 shared with LCD, pressure only\r\n");
  }
  if (!pressure_collect) {
    result = bme280_start_measurement();
    if (result != BME280_OK) { pressure_error(result); return; }
    pressure_start_tick = sl_sleeptimer_get_tick_count();
    pressure_collect = true;
    schedule_pressure(10u);
    return;
  }
  bme280_data_t sample;
  result = bme280_read_measurement(&sample);
  if (result == BME280_BUSY && !timed_out(pressure_start_tick)) {
    schedule_pressure(BUSY_POLL_MS);
    return;
  }
  if (result != BME280_OK) { pressure_error(result); return; }
  pressure_collect = false;
  ++pressure_samples;
  float pressure=sample.pressure_pa;
  advertising_pressure = (uint32_t)(pressure + 0.5f);
  advertising_pressure_valid = true;
  app_log_info("BME280 #%lu: Pressure=%lu Pa\r\n",
               (unsigned long)pressure_samples, (unsigned long)advertising_pressure);
  sl_status_t sc = sensor_uart_send_pressure(advertising_pressure, SAMPLE_PERIOD_MS,
                                             pressure_samples, "OK");
  if (sc != SL_STATUS_OK) app_log_error("BME280 UART error: 0x%04lx\r\n", (unsigned long)sc);
  publish_advertising_sample();
  memlcd_app_show_pressure(advertising_pressure, true, "OK", pressure_samples, SAMPLE_PERIOD_MS);
  uint32_t elapsed = sl_sleeptimer_tick_to_ms(
    (uint32_t)(sl_sleeptimer_get_tick_count() - pressure_start_tick));
  schedule_pressure(elapsed < SAMPLE_PERIOD_MS ? SAMPLE_PERIOD_MS - elapsed : 1u);
}

void app_init(void)
{
  // sl_system_init() already initialized the pins, USART0, I2C and timer.
  // Reinitializing USART0 here would reset the IOStream driver's hardware state.
  sl_status_t sc = sl_iostream_set_default(sl_iostream_vcom_handle);
  app_assert_status(sc);
  app_log_info("\r\nDHT20 sensor - VCOM 115200 8N1, flow control NONE\r\n");
  app_log_info("I2C0: SCL=PB00 (EXP7), SDA=PB01 (EXP9), 100 kHz, address=0x38\r\n");
  app_log_info("BLE device name: DHT20+BME280. Waiting for sensor data...\r\n");
  sensor_uart_init();
  bme280_bus_init(); // Deselect BME280 before the first LCD clocks.
  app_log_info("BME280: SCK=PC02, MOSI=PC00, MISO=PC01, CS=PD03 (EXP13/LED1).\r\n");
  app_log_info("Board controller: run serial vcom config handshake disable.\r\n");
  if (memlcd_app_init()) {
    memlcd_app_show_status("Waiting", SAMPLE_PERIOD_MS);
  } else {
    app_log_error("LCD initialization failed; sensor logging continues.\r\n");
  }
  schedule_sensor(SENSOR_CHECK, POWER_ON_DELAY_MS);
  schedule_pressure(POWER_ON_DELAY_MS);
}

void app_process_action(void)
{
  uint32_t old_period = SAMPLE_PERIOD_MS;
  uint32_t old_adv = sensor_uart_adv_ms();
  sensor_uart_process();
  if (old_period != SAMPLE_PERIOD_MS) {
    // Preserve any conversion already in flight; reschedule only idle sensors.
    if (sensor_state != SENSOR_COLLECT) {
      sensor_step_pending = false;
      schedule_sensor(sensor_state, 1u);
    }
    if (!pressure_collect) {
      pressure_step_pending = false;
      schedule_pressure(1u);
    }
  }
  if (old_period != SAMPLE_PERIOD_MS || old_adv != sensor_uart_adv_ms())
    memlcd_app_set_period(SAMPLE_PERIOD_MS);
  process_pressure();
  if (!sensor_step_pending) {
    return;
  }
  sensor_step_pending = false;
  dht20_result_t result;

  switch (sensor_state) {
    case SENSOR_CHECK:
      result = dht20_check_ready();
      if (result == DHT20_BUSY) {
        if (status_start_tick == 0u) {
          status_start_tick = sl_sleeptimer_get_tick_count();
        }
        if (!timed_out(status_start_tick)) {
          schedule_sensor(SENSOR_CHECK, BUSY_POLL_MS);
          return;
        }
      }
      if (result != DHT20_OK) {
        report_sensor_error(result);
        return;
      }
      status_start_tick = 0u;
      if (!sensor_ready) {
        app_log_info("DHT20 ready: status=0x%02X\r\n",
                     (unsigned int)dht20_get_diagnostics()->status);
        sensor_ready = true;
      }
      schedule_sensor(SENSOR_START, STATUS_SETTLE_MS);
      break;

    case SENSOR_START:
      result = dht20_start_measurement();
      if (result != DHT20_OK) {
        report_sensor_error(result);
        return;
      }
      measurement_start_tick = sl_sleeptimer_get_tick_count();
      schedule_sensor(SENSOR_COLLECT, MEASUREMENT_DELAY_MS);
      break;

    case SENSOR_COLLECT: {
      dht20_data_t sample;
      result = dht20_read_measurement(&sample);
      if (result == DHT20_BUSY && !timed_out(measurement_start_tick)) {
        schedule_sensor(SENSOR_COLLECT, BUSY_POLL_MS);
        return;
      }
      if (result != DHT20_OK) {
        report_sensor_error(result);
        return;
      }
      log_sample(&sample);
      // Schedule from measurement start so the normal sampling period is 2 s.
      uint32_t elapsed_ms = sl_sleeptimer_tick_to_ms(
        (uint32_t)(sl_sleeptimer_get_tick_count() - measurement_start_tick));
      schedule_sensor(SENSOR_START, elapsed_ms < SAMPLE_PERIOD_MS
                      ? SAMPLE_PERIOD_MS - elapsed_ms : 1u);
      break;
    }
  }
}

void sl_bt_on_event(sl_bt_msg_t *evt)
{
  sl_status_t sc;
  switch (SL_BT_MSG_ID(evt->header)) {
    case sl_bt_evt_system_boot_id:
      ble_connected = false;
      sc = sl_bt_advertiser_create_set(&advertising_set_handle);
      app_assert_status(sc);
      sc = sl_bt_advertiser_set_timing(advertising_set_handle,
               sensor_uart_adv_ms()*8u/5u,sensor_uart_adv_ms()*8u/5u,0,0);
      app_assert_status(sc);
      sc = sl_bt_advertiser_set_channel_map(advertising_set_handle, 7);
      app_assert_status(sc);
      fill_adv_packet(&advertising_data, FLAG, COMPANY_ID, "DHT20+BME280");
      publish_advertising_sample();
      sc = start_adv(&advertising_data, advertising_set_handle);
      app_assert_status(sc);
      app_log_info("DHT20+BME280 advertising started: interval=1000 ms, data refresh=2000 ms\r\n");
      break;
    case sl_bt_evt_connection_opened_id:
      ble_connected = true;
      break;
    case sl_bt_evt_connection_closed_id:
      ble_connected = false;
      publish_advertising_sample();
      // Keep custom sensor data; generate_data() would replace this packet.
      sc = start_adv(&advertising_data, advertising_set_handle);
      app_assert_status(sc);
      break;
    default:
      break;
  }
}
