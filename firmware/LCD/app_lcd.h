/* LCD interface for the DHT20 application. */
#ifndef APP_LCD_H_
#define APP_LCD_H_

#include <stdbool.h>
#include <stdint.h>

bool memlcd_app_init(void);
void memlcd_app_show_sample(int32_t temperature_centi, uint32_t humidity_centi,
                           uint32_t sample_number, uint32_t period_ms);
void memlcd_app_show_status(const char *status, uint32_t period_ms);
void memlcd_app_show_pressure(uint32_t pressure_pa, bool valid,
                             const char *status, uint32_t sample_number,
                             uint32_t period_ms);
void memlcd_app_set_period(uint32_t period_ms);
void memlcd_app_process_action(void);

#endif /* APP_LCD_H_ */
