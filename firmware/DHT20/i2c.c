#include "i2c.h"
#include "sl_i2cspm_instances.h"

#define LAB2_I2C_DEVICE sl_i2cspm_inst

static I2C_TransferReturn_TypeDef transfer(uint8_t address, uint16_t flags,
                                         uint8_t *data0, size_t length0,
                                         uint8_t *data1, size_t length1)
{
    I2C_TransferSeq_TypeDef sequence = {0};
    sequence.addr = (uint16_t)address << 1;
    sequence.flags = flags;
    sequence.buf[0].data = data0;
    sequence.buf[0].len = (uint16_t)length0;
    sequence.buf[1].data = data1;
    sequence.buf[1].len = (uint16_t)length1;
    return I2CSPM_Transfer(LAB2_I2C_DEVICE, &sequence);
}

I2C_TransferReturn_TypeDef i2c_write(uint8_t address, const uint8_t *data, size_t length)
{
    return transfer(address, I2C_FLAG_WRITE, (uint8_t *)data, length, NULL, 0);
}

I2C_TransferReturn_TypeDef i2c_read(uint8_t address, uint8_t *data, size_t length)
{
    /* EMLIB uses buf[0] for a pure read, just as in the original wrapper. */
    return transfer(address, I2C_FLAG_READ, data, length, NULL, 0);
}

I2C_TransferReturn_TypeDef i2c_write_read(uint8_t address, const uint8_t *write_data,
                                      size_t write_length, uint8_t *read_data,
                                      size_t read_length)
{
    return transfer(address, I2C_FLAG_WRITE_READ, (uint8_t *)write_data,
                    write_length, read_data, read_length);
}

I2C_TransferReturn_TypeDef i2c_write_register(uint8_t address, uint8_t reg, uint8_t value)
{
    uint8_t packet[2] = {reg, value};
    return i2c_write(address, packet, sizeof(packet));
}

I2C_TransferReturn_TypeDef i2c_read_registers(uint8_t address, uint8_t start_reg,
                                          uint8_t *data, size_t length)
{
    return i2c_write_read(address, &start_reg, 1, data, length);
}

