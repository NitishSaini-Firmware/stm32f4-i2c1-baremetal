#ifndef I2C1_DRIVER_H
#define I2C1_DRIVER_H

#include <stdint.h>

#define I2C1_APB1_MHZ   16U       // APB1 clock in MHz (default HSI = 16)
#define I2C1_TIMEOUT    100000U   // loop timeout (adjust if CPU clock changes)

typedef enum {
    I2C_OK = 0,
    I2C_ERR_BUSY,
    I2C_ERR_NACK,
    I2C_ERR_TIMEOUT,
    I2C_ERR_PARAM
} i2c_status_t;

// 7-bit unshifted dev_addr (e.g. MPU-6050 = 0x68)
i2c_status_t I2C1_BusRecover(void);
i2c_status_t I2C1_Init(void);
i2c_status_t I2C1_WriteReg(uint8_t dev_addr, uint8_t reg_addr, uint8_t data);
i2c_status_t I2C1_ReadReg(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data);
i2c_status_t I2C1_ReadMulti(uint8_t dev_addr, uint8_t reg_addr, uint8_t *buf, uint16_t len);

#endif