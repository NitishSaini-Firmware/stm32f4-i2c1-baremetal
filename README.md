# Bare-Metal I2C1 Driver (STM32F4 / C)

A lightweight, register-level I2C1 polling driver written from scratch for STM32F4 microcontrollers using CMSIS bit definitions (`stm32f4xx.h`). Built without STM32 HAL to maintain direct control over bus timing, error handling, and hardware recovery.

## Why this exists
HAL I2C drivers add heavy abstraction layers and often hide STM32F4 hardware quirks such as stuck buses after an MCU reset or 2-byte read lockups. This driver talks directly to I2C1 and GPIOB registers with polling timeouts, NACK handling, and deterministic read termination.

## Core Architecture
- **Hardware Setup:** Targets STM32F4 I2C1 on `PB6` (SCL) and `PB7` (SDA) in `AF4` open-drain mode at 100 kHz Standard Mode (16 MHz APB1 default via `I2C1_APB1_MHZ`; requires external 2.2k-4.7k pull-ups).
- **Stuck Bus Recovery:** `I2C1_BusRecover()` configures `PB6`/`PB7` as open-drain GPIO outputs, clocks `SCL` up to 9 times until a stuck `SDA` line releases, sends a manual `STOP`, and pulses `SWRST`.
- **Multi-Byte Read Logic:** `I2C1_ReadMulti()` handles 1-byte reads, 2-byte reads (`POS = 1`, `ACK = 0` with cleanup on both success and timeout paths), and 3+ byte burst reads using the RM0090 `BTF` sequence.
- **ISR Window Safety:** Uses `__disable_irq()` / `__enable_irq()` across the critical `ADDR` clear to `STOP` sequence so interrupts cannot delay `STOP` past the byte transfer.
- **Timeout & Error Guards:** Protects all polling loops with `I2C1_TIMEOUT`, checks `BUSY` and pending `STOP` before starting, exits early on `AF` (NACK), and rejects `NULL` pointers or `len == 0`.

## Usage Example (MPU-6050)
Pass 7-bit unshifted device addresses (e.g., `0x68` for MPU-6050):

```c
#include "i2c1_driver.h"

uint8_t id = 0;
uint8_t raw[14];

if (I2C1_Init() == I2C_OK) {
    I2C1_ReadReg(0x68, 0x75, &id);         // Read WHO_AM_I
    I2C1_WriteReg(0x68, 0x6B, 0x00);       // Wake sensor
    I2C1_ReadMulti(0x68, 0x3B, raw, 14);   // Burst read accel/temp/gyro
}