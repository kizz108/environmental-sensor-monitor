#include "BME280.h"
#include "lcd.h"
#include "lcd_usart_config.h"
#include "em_gpio.h"
#include "em_usart.h"
#include "sl_clock_manager.h"
#include "sl_sleeptimer.h"
#include "sl_udelay.h"
#include <math.h>
#include <stddef.h>

#define SPI_TIMEOUT_MS 10u
/* EXP13 / PD03 is shared with the mainboard LED1. */
#define CS_PORT gpioPortD
#define CS_PIN 3u

static struct {
  uint16_t t1, p1;
  int16_t t2, t3, p2, p3, p4, p5, p6, p7, p8, p9;
} calibration;
static bme280_diagnostics_t diagnostics;
static bool ready;
static bool conversion_pending;
static uint32_t conversion_tick;

static uint16_t u16(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

void bme280_bus_init(void)
{
  sl_clock_manager_enable_bus_clock(SL_BUS_CLOCK_GPIO);
  GPIO_PinModeSet(CS_PORT, CS_PIN, gpioModePushPull, 1);
  GPIO_PinModeSet(SL_MEMLCD_SPI_CS_PORT, SL_MEMLCD_SPI_CS_PIN,
                  gpioModePushPull, 0);
  GPIO_PinModeSet(gpioPortC, 1, gpioModeInput, 0);
}

static bool wait_flag(uint32_t flag)
{
  uint32_t start = sl_sleeptimer_get_tick_count();
  while ((USART2->STATUS & flag) == 0u) {
    if ((uint32_t)(sl_sleeptimer_get_tick_count() - start)
        >= sl_sleeptimer_ms_to_tick(SPI_TIMEOUT_MS)) return false;
  }
  return true;
}

static bool exchange(uint8_t tx, uint8_t *rx)
{
  if (!wait_flag(USART_STATUS_TXBL)) return false;
  USART2->TXDATA = tx;
  if (!wait_flag(USART_STATUS_RXDATAV)) return false;
  *rx = (uint8_t)USART2->RXDATA;
  return true;
}

static void begin_transaction(void)
{
  /* LCD transfers are synchronous and complete before returning to app.c.
   * Both devices remain deselected while changing baud rate and routing.
   */
  GPIO_PinOutSet(CS_PORT, CS_PIN);
  GPIO_PinOutClear(SL_MEMLCD_SPI_CS_PORT, SL_MEMLCD_SPI_CS_PIN);
  sl_clock_manager_enable_bus_clock(SL_BUS_CLOCK_USART2);
  USART_InitSync_TypeDef init = USART_INITSYNC_DEFAULT;
  init.baudrate = 100000u;
  init.clockMode = usartClockMode0;
  init.msbf = true;
  USART_InitSync(USART2, &init);
  GPIO_PinModeSet(gpioPortC, 0, gpioModePushPull, 0);
  GPIO_PinModeSet(gpioPortC, 2, gpioModePushPull, 0);
  GPIO->USARTROUTE[2].TXROUTE = (gpioPortC << _GPIO_USART_TXROUTE_PORT_SHIFT)
                              | (0u << _GPIO_USART_TXROUTE_PIN_SHIFT);
  GPIO->USARTROUTE[2].CLKROUTE = (gpioPortC << _GPIO_USART_CLKROUTE_PORT_SHIFT)
                               | (2u << _GPIO_USART_CLKROUTE_PIN_SHIFT);
  GPIO->USARTROUTE[2].RXROUTE = (gpioPortC << _GPIO_USART_RXROUTE_PORT_SHIFT)
                              | (1u << _GPIO_USART_RXROUTE_PIN_SHIFT);
  GPIO->USARTROUTE[2].ROUTEEN = GPIO_USART_ROUTEEN_TXPEN
                              | GPIO_USART_ROUTEEN_CLKPEN
                              | GPIO_USART_ROUTEEN_RXPEN;
  USART2->CMD = USART_CMD_CLEARRX | USART_CMD_CLEARTX;
  GPIO_PinOutClear(CS_PORT, CS_PIN);
  sl_udelay_wait(1);
}

static void end_transaction(void)
{
  sl_udelay_wait(1);
  GPIO_PinOutSet(CS_PORT, CS_PIN);
  /* Restore LCD clock/mode even after a timeout. Its driver retains its own
   * byte-bit reversal; BME280 sends ordinary MSB-first bytes instead.
   */
  USART2->CMD = USART_CMD_CLEARRX | USART_CMD_CLEARTX;
  const sl_memlcd_t *display = lcd_get();
  if (display != NULL) (void)lcd_refresh(display);
}

static bool read_registers(uint8_t address, uint8_t *data, size_t length)
{
  uint8_t ignored;
  begin_transaction();
  bool ok = exchange(address | 0x80u, &ignored);
  for (size_t i = 0; ok && i < length; ++i) ok = exchange(0, &data[i]);
  if (ok) ok = wait_flag(USART_STATUS_TXC);
  end_transaction();
  return ok;
}

static bool write_register(uint8_t address, uint8_t value)
{
  uint8_t ignored;
  begin_transaction();
  bool ok = exchange(address & 0x7fu, &ignored) && exchange(value, &ignored);
  if (ok) ok = wait_flag(USART_STATUS_TXC);
  end_transaction();
  return ok;
}

const bme280_diagnostics_t *bme280_get_diagnostics(void)
{
  return &diagnostics;
}

bme280_result_t bme280_init(void)
{
  uint8_t trim[24];
  ready = false;
  conversion_pending = false;
  if (!read_registers(0xd0, &diagnostics.chip_id, 1)) return BME280_SPI_ERROR;
  if (diagnostics.chip_id != 0x60u) return BME280_BAD_ID;
  if (!read_registers(0xf3, &diagnostics.status, 1)) return BME280_SPI_ERROR;
  if ((diagnostics.status & 0x09u) != 0u) return BME280_BUSY;
  if (!read_registers(0x88, trim, sizeof(trim))) return BME280_SPI_ERROR;
  calibration.t1 = u16(trim);
  calibration.t2 = (int16_t)u16(trim + 2);
  calibration.t3 = (int16_t)u16(trim + 4);
  calibration.p1 = u16(trim + 6);
  calibration.p2 = (int16_t)u16(trim + 8);
  calibration.p3 = (int16_t)u16(trim + 10);
  calibration.p4 = (int16_t)u16(trim + 12);
  calibration.p5 = (int16_t)u16(trim + 14);
  calibration.p6 = (int16_t)u16(trim + 16);
  calibration.p7 = (int16_t)u16(trim + 18);
  calibration.p8 = (int16_t)u16(trim + 20);
  calibration.p9 = (int16_t)u16(trim + 22);
  if (calibration.t1 == 0u || calibration.t1 == 0xffffu
      || calibration.p1 == 0u || calibration.p1 == 0xffffu)
    return BME280_CALIBRATION_ERROR;
  /* Sleep, humidity disabled, filter off, four-wire SPI.
   * Temperature x1 + pressure x1, forced mode on each start.
   */
  if (!write_register(0xf4, 0x24) || !write_register(0xf2, 0)
      || !write_register(0xf5, 0) || !write_register(0xf4, 0x24))
    return BME280_SPI_ERROR;
  ready = true;
  return BME280_OK;
}

bme280_result_t bme280_start_measurement(void)
{
  if (!ready) return BME280_NOT_READY;
  if (conversion_pending) return BME280_BUSY;
  if (!write_register(0xf4, 0x25)) return BME280_SPI_ERROR;
  conversion_tick = sl_sleeptimer_get_tick_count();
  conversion_pending = true;
  return BME280_OK;
}

bme280_result_t bme280_read_measurement(bme280_data_t *sample)
{
  uint8_t raw[6];
  if (sample == NULL) return BME280_INVALID_ARGUMENT;
  if (!ready || !conversion_pending) return BME280_NOT_READY;
  if ((uint32_t)(sl_sleeptimer_get_tick_count() - conversion_tick)
      < sl_sleeptimer_ms_to_tick(10)) return BME280_BUSY;
  if (!read_registers(0xf3, &diagnostics.status, 1)) return BME280_SPI_ERROR;
  if ((diagnostics.status & 0x09u) != 0u) return BME280_BUSY;
  if (!read_registers(0xf7, raw, sizeof(raw))) return BME280_SPI_ERROR;
  uint32_t adc_p = ((uint32_t)raw[0] << 12) | ((uint32_t)raw[1] << 4) | (raw[2] >> 4);
  uint32_t adc_t = ((uint32_t)raw[3] << 12) | ((uint32_t)raw[4] << 4) | (raw[5] >> 4);
  if (adc_p == 0x80000u || adc_t == 0x80000u) return BME280_NOT_READY;

  /* Bosch BME280 datasheet, Appendix A: compensate pressure using the
   * temperature from THIS conversion, never the separate DHT20 sensor.
   */
  double t = (double)adc_t / 131072.0 - calibration.t1 / 8192.0;
  double fine = ((double)adc_t / 16384.0 - calibration.t1 / 1024.0)
                * calibration.t2 + t * t * calibration.t3;
  double v1 = fine / 2.0 - 64000.0;
  double v2 = v1 * v1 * calibration.p6 / 32768.0
              + v1 * calibration.p5 * 2.0;
  v2 = v2 / 4.0 + calibration.p4 * 65536.0;
  v1 = (calibration.p3 * v1 * v1 / 524288.0 + calibration.p2 * v1) / 524288.0;
  v1 = (1.0 + v1 / 32768.0) * calibration.p1;
  if (v1 == 0.0) return BME280_CALIBRATION_ERROR;
  double p = (1048576.0 - adc_p - v2 / 4096.0) * 6250.0 / v1;
  p += (calibration.p9 * p * p / 2147483648.0
        + p * calibration.p8 / 32768.0 + calibration.p7) / 16.0;
  if (!isfinite(p) || p < 30000.0 || p > 110000.0) return BME280_NOT_READY;
  bme280_data_t result = { adc_p, (float)p };
  *sample = result;
  conversion_pending = false;
  return BME280_OK;
}

bool bme280_read(bme280_data_t *sample)
{
  if (sample == NULL || bme280_start_measurement() != BME280_OK) return false;
  for (unsigned waited = 0; waited < 200; waited += 10) {
    sl_sleeptimer_delay_millisecond(10);
    bme280_result_t result = bme280_read_measurement(sample);
    if (result != BME280_BUSY) {
      conversion_pending = false;
      return result == BME280_OK;
    }
  }
  conversion_pending = false;
  return false;
}
