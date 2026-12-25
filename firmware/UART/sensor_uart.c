/* DHT20 telemetry to the PC over the existing USART0 VCOM stream.
 * UART pins, baud rate and driver initialization are owned by the SDK.
 */
#include "sensor_uart.h"
#include "sl_iostream.h"
#include "sl_iostream_init_usart_instances.h"
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include "sl_sleeptimer.h"
#include "uart_frame.h"

static uint32_t period_ms = 2000u;
static uint32_t adv_ms = 1000u;
static uint32_t heartbeat_tick, receive_tick, sample_tick; // Lưu thời điểm heartbeat, nhận UART và lấy mẫu cảm biến
static int32_t latest_temperature;
static uint32_t latest_humidity;
static bool latest_valid;
static char incoming[128]; // Bộ đệm nhận lệnh từ PC
static size_t incoming_used;
static bool incoming_dropping; // Cờ báo đang loại bỏ khung dữ liệu lỗi

static sl_status_t send_body(const char *body)
{
  char frame[160];
  int n = uart_frame_encode(frame, sizeof frame, body);
  return n ? sl_iostream_write(sl_iostream_vcom_handle, frame, (size_t)n)
           : SL_STATUS_INVALID_PARAMETER;
}

static void report_period(const char *prefix)
{
  char body[64];
  snprintf(body, sizeof body, "%s,%lu", prefix, (unsigned long)period_ms);
  (void)send_body(body);
}

uint32_t sensor_uart_period_ms(void) { return period_ms; }
uint32_t sensor_uart_adv_ms(void) { return adv_ms; }

static void report_config(const char *prefix)
{
  char body[80];
  snprintf(body,sizeof body,"%s,%lu,%lu",prefix,(unsigned long)period_ms,
           (unsigned long)adv_ms);
  (void)send_body(body);
}

// Kiểm tra cấu hình nhận từ PC
static bool parse_config(const char *text, uint32_t values[2])
{
  for (unsigned i=0;i<2;++i) {
    uint32_t value=0;
    if (*text<'0' || *text>'9') return false;
    while (*text>='0' && *text<='9') {
      if (value>600000u/10u) return false;
      value=value*10u+(unsigned)(*text++-'0');
    }
    if (value>600000u || (i<1 ? *text!=',' : *text!=0)) return false;
    values[i]=value;
    if (i<1) ++text;
  }
  return values[0]>=100u && values[0]<=600000u && values[1]>=20u &&
         values[1]<=10240u && values[1]%5u==0;
}

void sensor_uart_init(void)
{
  // Thiết lập chu kỳ mặc định
  period_ms = 2000u;
  adv_ms = 1000u;

  incoming_used = 0;
  incoming_dropping = latest_valid = false;
  heartbeat_tick = sl_sleeptimer_get_tick_count();
  report_period("PERIOD");
  report_config("CFG");
}

//Xử lý lệnh từ PC
static void receive_command(void)
{
  incoming[incoming_used] = 0;
  if (!uart_frame_decode(incoming)) {
    (void)send_body("ERR,FRAME,CRC_OR_FORMAT");
    return;
  }
  if (!strcmp(incoming,"GET_CFG")) report_config("CFG");
  else if (!strncmp(incoming,"SET_CFG,",8)) {
    uint32_t values[2];
    if (!parse_config(incoming+8,values)) {
      (void)send_body("ERR,SET_CFG,RANGE_OR_FORMAT"); return;
    }
    if (sensor_uart_apply_config(values[0],values[1])!=SL_STATUS_OK) {
      (void)send_body("ERR,SET_CFG,APPLY_FAILED"); return;
    }
    if (period_ms!=values[0]) latest_valid=false;
    period_ms=values[0]; adv_ms=values[1];
    report_config("ACK,SET_CFG"); report_config("CFG"); report_period("PERIOD");
  }
  else if (!strcmp(incoming, "GET_PERIOD")) report_period("PERIOD");
  else if (!strcmp(incoming, "PING")) {
    (void)send_body("PONG");
    report_period("PERIOD");
  } else if (!strncmp(incoming, "SET_PERIOD,", 11)) {
    const char *s = incoming + 11;
    uint32_t value = 0;
    bool valid = *s != 0;
    for (; *s; ++s) {
      if (*s < '0' || *s > '9' || value > 600000u / 10u) { valid = false; break; }
      value = value * 10u + (unsigned)(*s - '0');
    }
    if (!valid || value < 100u || value > 600000u) {
      (void)send_body("ERR,SET_PERIOD,RANGE_100_600000");
      return;
    }
    if (period_ms != value) latest_valid = false;
    period_ms = value;
    report_period("ACK,SET_PERIOD");
    report_period("PERIOD");
    report_config("CFG");
  } else (void)send_body("ERR,COMMAND,UNKNOWN");
}

//Tiếp nhận dữ liệu UART
void sensor_uart_process(void)
{
  uint32_t now = sl_sleeptimer_get_tick_count();
  if ((incoming_used || incoming_dropping) &&
      (uint32_t)(now - receive_tick) >= sl_sleeptimer_ms_to_tick(1000u)) {
    incoming_used = 0; incoming_dropping = false;
    (void)send_body("ERR,FRAME,TIMEOUT");
  }
  /* Bare-metal IOStream read is non-blocking; cap work per main-loop pass. */
  for (unsigned budget = 0; budget < 128; ++budget) {
    char ch; size_t read = 0;
    if (sl_iostream_read(sl_iostream_vcom_handle, &ch, 1, &read) != SL_STATUS_OK || !read) break;
    receive_tick = now;
    if (ch == '$') { incoming_used = 0; incoming_dropping = false; }
    if (ch == '\r' || ch == '\n') {
      if (incoming_dropping) (void)send_body("ERR,FRAME,OVERFLOW_OR_BINARY");
      else if (incoming_used) receive_command();
      incoming_used = 0; incoming_dropping = false;
    } else if (!incoming_dropping) {
      if ((unsigned char)ch < 32 || (unsigned char)ch > 126 || incoming_used >= sizeof incoming - 1) {
        incoming_used = 0; incoming_dropping = true;
      } else incoming[incoming_used++] = ch;
    }
  }
  if ((uint32_t)(now - heartbeat_tick) >= sl_sleeptimer_ms_to_tick(1000u)) {
    heartbeat_tick = now;
    report_period("PERIOD");
  }
}

//Gửi nhiệt độ và độ ẩm
sl_status_t sensor_uart_send_sample(int32_t temperature_centi,
                                    uint32_t humidity_centi,
                                    uint32_t period_ms,
                                    uint32_t sample_number)
{
  latest_temperature = temperature_centi;
  latest_humidity = humidity_centi;
  sample_tick = sl_sleeptimer_get_tick_count();
  latest_valid = true;
  char frame[96];
  uint32_t magnitude = temperature_centi < 0
                       ? (uint32_t)(-(int64_t)temperature_centi)
                       : (uint32_t)temperature_centi;
  int length = snprintf(frame, sizeof(frame),
                        "$DHT20,%s%lu.%02lu,%lu.%02lu,%lu,%lu,OK\r\n",
                        temperature_centi < 0 ? "-" : "",
                        (unsigned long)(magnitude / 100u),
                        (unsigned long)(magnitude % 100u),
                        (unsigned long)(humidity_centi / 100u),
                        (unsigned long)(humidity_centi % 100u),
                        (unsigned long)period_ms,
                        (unsigned long)sample_number);
  if (length < 0 || (size_t)length >= sizeof(frame)) {
    return SL_STATUS_INVALID_PARAMETER;
  }
  return sl_iostream_write(sl_iostream_vcom_handle, frame, (size_t)length);
}

sl_status_t sensor_uart_send_error(const char *reason, uint32_t period_ms,
                                   uint32_t last_sample_number)
{
  latest_valid = false;
  if (reason == NULL) {
    return SL_STATUS_INVALID_PARAMETER;
  }
  char frame[96];
  int length = snprintf(frame, sizeof(frame), "$DHT20,,,%lu,%lu,%s\r\n",
                        (unsigned long)period_ms,
                        (unsigned long)last_sample_number, reason);
  if (length < 0 || (size_t)length >= sizeof(frame)) {
    return SL_STATUS_INVALID_PARAMETER;
  }
  return sl_iostream_write(sl_iostream_vcom_handle, frame, (size_t)length);
}

sl_status_t sensor_uart_send_pressure(uint32_t pressure_pa, uint32_t period_ms,
                                      uint32_t sample_number, const char *status)
{
  if (status == NULL) return SL_STATUS_INVALID_PARAMETER;
  if (pressure_pa != UINT32_MAX && !strcmp(status, "OK") && latest_valid &&
      (uint32_t)(sl_sleeptimer_get_tick_count() - sample_tick)
          <= sl_sleeptimer_ms_to_tick(period_ms + 250u)) {
    char body[100];
    uint32_t magnitude = latest_temperature < 0
        ? (uint32_t)(-(int64_t)latest_temperature) : (uint32_t)latest_temperature;
    snprintf(body, sizeof body, "DATA,%s%lu.%02lu,%lu.%02lu,%lu.%02lu",
             latest_temperature < 0 ? "-" : "",
             (unsigned long)(magnitude / 100u), (unsigned long)(magnitude % 100u),
             (unsigned long)(latest_humidity / 100u), (unsigned long)(latest_humidity % 100u),
             (unsigned long)(pressure_pa / 100u), (unsigned long)(pressure_pa % 100u));
    sl_status_t sc = send_body(body);
    if (sc != SL_STATUS_OK) return sc;
  }
  char frame[96];
  int length;
  if (pressure_pa == UINT32_MAX) {
    length = snprintf(frame, sizeof(frame), "$BME280,,%lu,%lu,%s\r\n",
                      (unsigned long)period_ms, (unsigned long)sample_number, status);
  } else {
    length = snprintf(frame, sizeof(frame), "$BME280,%lu,%lu,%lu,%s\r\n",
                      (unsigned long)pressure_pa, (unsigned long)period_ms,
                      (unsigned long)sample_number, status);
  }
  if (length < 0 || (size_t)length >= sizeof(frame)) return SL_STATUS_INVALID_PARAMETER;
  return sl_iostream_write(sl_iostream_vcom_handle, frame, (size_t)length);
}
