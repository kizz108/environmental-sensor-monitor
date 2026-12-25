#ifndef _CUSTOM_ADV_H_
#define _CUSTOM_ADV_H_

#include <stdbool.h>
#include <stdint.h>
#include "sl_bt_api.h"

#define NAME_MAX_LENGTH 12
#define FLAG 0x06
#define COMPANY_ID 0x02FF

typedef struct {
  uint8_t len_flags, type_flags, val_flags;
  uint8_t len_manuf, type_manuf, company_LO, company_HI;
  uint8_t sensor_data[4]; // AtttBhhh: tenths; negative temperature tag C; BFFF = 100% RH
  uint8_t pressure_data[4]; // CddddddF: six BCD digits in Pa (hPa * 100); CFFFFFFF invalid
  uint8_t len_name, type_name;
  char name[NAME_MAX_LENGTH];
  char dummy;
  uint8_t data_size;
} CustomAdv_t;

void fill_adv_packet(CustomAdv_t *packet, uint8_t flags,
                     uint16_t company_id, const char *name);
sl_status_t start_adv(CustomAdv_t *packet, uint8_t handle);
sl_status_t update_adv_data(CustomAdv_t *packet, uint8_t handle,
                            int32_t temperature_centi, uint32_t humidity_centi,
                            bool valid);
void set_adv_pressure(CustomAdv_t *packet, uint32_t pressure_pa, bool valid);
#endif
