/*
 * lcd.c
 *
 *  Created on: Nov 4, 2024
 *      Author: Phat_Dang
 */
/* DHT20 temperature/humidity and BME280 pressure dashboard. */
#include "app_lcd.h"
#include "sensor_uart.h"
#include <stdio.h>
#include "sl_board_control.h"
#include "glib.h"
#include "dmd.h"

static GLIB_Context_t glibContext;
static bool display_ready;
static uint32_t displayed_samples;
static uint32_t displayed_pressure_samples;
static uint32_t displayed_pressure;
static bool pressure_valid;
static const char *pressure_status = "Waiting";
static int32_t dht_temperature;
static uint32_t dht_humidity;
static bool dht_valid;
static const char *dht_status = "Waiting";
static uint32_t display_period = 2000u;

static void redraw(void);

static void draw_line(uint8_t line, const char *text)
{
  GLIB_drawStringOnLine(&glibContext, text, line,
                       GLIB_ALIGN_LEFT, 3, 3, true);
}

static void draw_common(uint32_t period_ms, const char *status)
{
  char text[32];
  draw_line(0, "DHT20 + BME280");
  snprintf(text, sizeof(text), "DHT: %s", status);
  draw_line(4, text);
  if (pressure_valid) {
    snprintf(text, sizeof(text), "P: %lu.%02lu hPa",
             (unsigned long)(displayed_pressure / 100u),
             (unsigned long)(displayed_pressure % 100u));
  } else {
    snprintf(text, sizeof(text), "P: -- hPa");
  }
  draw_line(6, text);
  snprintf(text, sizeof(text), "BME: %s", pressure_status);
  draw_line(7, text);
  snprintf(text, sizeof(text), "Samples: %lu", (unsigned long)displayed_samples);
  draw_line(9, text);
  snprintf(text, sizeof(text), "BLE adv: %lu ms", (unsigned long)sensor_uart_adv_ms());
  draw_line(10, text);
  snprintf(text, sizeof(text), "Sam period: %lu ms", (unsigned long)period_ms);
  draw_line(11, text);
}

bool memlcd_app_init(void)
{
  display_ready = false;
  displayed_samples = 0u;
  displayed_pressure_samples = 0u;
  if (sl_board_enable_display() != SL_STATUS_OK
      || DMD_init(NULL) != DMD_OK
      || GLIB_contextInit(&glibContext) != GLIB_OK) {
    return false;
  }
  glibContext.backgroundColor = White;
  glibContext.foregroundColor = Black;
  if (GLIB_setFont(&glibContext, (GLIB_Font_t *)&GLIB_FontNarrow6x8) != GLIB_OK) {
    return false;
  }
  display_ready = true;
  return true;
}

static void redraw(void)
{
  if (!display_ready) return;
  char text[32];
  uint32_t magnitude = dht_temperature < 0
                       ? (uint32_t)(-(int64_t)dht_temperature)
                       : (uint32_t)dht_temperature;
  GLIB_clear(&glibContext);
  if (dht_valid) {
    snprintf(text, sizeof(text), "Temp: %s%lu.%02lu C",
             dht_temperature < 0 ? "-" : "",
             (unsigned long)(magnitude / 100u), (unsigned long)(magnitude % 100u));
    draw_line(2, text);
    snprintf(text, sizeof(text), "Humidity: %lu.%02lu %%",
             (unsigned long)(dht_humidity / 100u), (unsigned long)(dht_humidity % 100u));
    draw_line(3, text);
  } else {
    draw_line(2, "Temp: -- C");
    draw_line(3, "Humidity: -- %");
  }
  draw_common(display_period, dht_status);
  DMD_updateDisplay();
}

void memlcd_app_show_sample(int32_t temperature_centi, uint32_t humidity_centi,
                           uint32_t sample_number, uint32_t period_ms)
{
  dht_temperature = temperature_centi;
  dht_humidity = humidity_centi;
  dht_valid = true;
  dht_status = "OK";
  displayed_samples = sample_number;
  display_period = period_ms;
  redraw();
}

void memlcd_app_show_status(const char *status, uint32_t period_ms)
{
  dht_valid = false;
  dht_status = status;
  display_period = period_ms;
  redraw();
}

void memlcd_app_show_pressure(uint32_t pressure_pa, bool valid,
                             const char *status, uint32_t sample_number,
                             uint32_t period_ms)
{
  displayed_pressure = pressure_pa;
  displayed_pressure_samples = sample_number;
  pressure_valid = valid;
  pressure_status = status;
  display_period = period_ms;
  redraw();
}

void memlcd_app_set_period(uint32_t period_ms)
{
  display_period = period_ms;
  redraw();
}

void memlcd_app_process_action(void)
{
  // Updates are requested explicitly after a sensor result or error.
}
