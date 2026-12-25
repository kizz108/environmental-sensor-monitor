/***************************************************************************//**
 * @file custom_adv.c
 * @brief customize advertising
 *******************************************************************************
 * # License
 * <b>Copyright 2020 Silicon Laboratories Inc. www.silabs.com</b>
 *******************************************************************************
 *
 * The licensor of this software is Silicon Laboratories Inc. Your use of this
 * software is governed by the terms of Silicon Labs Master Software License
 * Agreement (MSLA) available at
 * www.silabs.com/about-us/legal/master-software-license-agreement. This
 * software is distributed to you in Source Code format and is governed by the
 * sections of the MSLA applicable to Source Code.
 *
 ******************************************************************************/

/* Eight sensor bytes: AtttBhhhCddddddF; tenths C/RH and hundredths hPa. */
#include "custom_adv.h"
#include <string.h>

static uint16_t bcd4(uint32_t value)
{
  return (uint16_t)(((value / 1000u) << 12)
                   | (((value / 100u) % 10u) << 8)
                   | (((value / 10u) % 10u) << 4)
                   | (value % 10u));
}

static void encode_sample(uint8_t output[4], int32_t temperature_centi,
                          uint32_t humidity_centi, bool valid)
{
  // AFFF BFFF denotes an unavailable/invalid DHT sample.
  uint16_t temperature = 0x0fffu;
  uint16_t humidity = 0x0fffu;
  uint8_t tag = 0xau;
  if (valid && temperature_centi >= -9999 && temperature_centi <= 9999
      && humidity_centi <= 10000u) {
    uint32_t magnitude = temperature_centi < 0
                         ? (uint32_t)(-temperature_centi)
                         : (uint32_t)temperature_centi;
    tag = temperature_centi < 0 ? 0xcu : 0xau;
    // Drop the second decimal digit; UART and LCD retain their precision.
    temperature = bcd4(magnitude / 10u);
    // Three digits cannot hold 1000: BFFF with valid temperature means 100% RH.
    humidity = humidity_centi == 10000u ? 0x0fffu : bcd4(humidity_centi / 10u);
  }
  output[0] = (uint8_t)((tag << 4) | (temperature >> 8));
  output[1] = (uint8_t)temperature;
  output[2] = (uint8_t)(0xb0u | (humidity >> 8));
  output[3] = (uint8_t)humidity;
}

void fill_adv_packet(CustomAdv_t *packet, uint8_t flags,
                     uint16_t company_id, const char *name)
{
  memset(packet, 0, sizeof(*packet));
  packet->len_flags = 2;
  packet->type_flags = 0x01;
  packet->val_flags = flags;

  //Goi tin
  packet->len_manuf = 11; // type(1) + company(2) + DHT20(4) + pressure(4)
  packet->type_manuf = 0xff;

  packet->company_LO = (uint8_t)company_id  & 0xFF;;
  packet->company_HI = (uint8_t)(company_id >> 8)  & 0xFF;;

  encode_sample(packet->sensor_data, 0, 0, false);
  set_adv_pressure(packet, 0, false);
  size_t length = strlen(name);

  packet->type_name = length > NAME_MAX_LENGTH ? 0x08 : 0x09;
  if (length > NAME_MAX_LENGTH) length = NAME_MAX_LENGTH;
  memcpy(packet->name, name, length);
  packet->len_name = (uint8_t)(length + 1u);
  packet->data_size = (uint8_t)(3u + 1u + packet->len_manuf + 1u + packet->len_name);
}

sl_status_t start_adv(CustomAdv_t *packet, uint8_t handle)
{
  sl_status_t status = sl_bt_legacy_advertiser_set_data(
    handle, 0, packet->data_size, (const uint8_t *)packet);
  if (status != SL_STATUS_OK) return status;
  return sl_bt_legacy_advertiser_start(handle, sl_bt_legacy_advertiser_connectable);
}

sl_status_t update_adv_data(CustomAdv_t *packet, uint8_t handle,
                            int32_t temperature_centi, uint32_t humidity_centi,
                            bool valid)
{
  encode_sample(packet->sensor_data, temperature_centi, humidity_centi, valid);
  return sl_bt_legacy_advertiser_set_data(
    handle, 0, packet->data_size, (const uint8_t *)packet);
}

void set_adv_pressure(CustomAdv_t *packet, uint32_t pressure_pa, bool valid)
{
  uint32_t value = 0xffffffu;
  if (valid && pressure_pa >= 30000u && pressure_pa <= 110000u) {
    value = ((uint32_t)bcd4(pressure_pa / 10000u) << 16)
            | bcd4(pressure_pa % 10000u);
  }
  packet->pressure_data[0] = (uint8_t)(0xc0u | (value >> 20));
  packet->pressure_data[1] = (uint8_t)(value >> 12);
  packet->pressure_data[2] = (uint8_t)(value >> 4);
  packet->pressure_data[3] = (uint8_t)((value << 4) | 0x0fu);
}
