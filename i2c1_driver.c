#include "i2c1_driver.h"
#include "stm32f4xx.h"

// PB6 = SCL, PB7 = SDA (AF4, external 2.2k-4.7k pull-ups required)
// If BusRecover() is called standalone, call I2C1_Init() after to restore AF4
i2c_status_t I2C1_BusRecover(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;

    GPIOB->MODER &= ~((3U<<12)|(3U<<14));
    GPIOB->MODER |= ((1U<<12)|(1U<<14));
    GPIOB->OTYPER |= ((1U<<6)|(1U<<7));
    GPIOB->PUPDR &= ~((3U<<12)|(3U<<14));

    GPIOB->BSRR = (1U<<6)|(1U<<7);
    for(volatile uint32_t d=0; d<500; d++){}

    if(!(GPIOB->IDR & (1U<<7))){
        for(uint8_t i=0; i<9; i++){
            GPIOB->BSRR = (1U<<22); // SCL low
            for(volatile uint32_t d=0; d<500; d++){}
            GPIOB->BSRR = (1U<<6);  // SCL high
            for(volatile uint32_t d=0; d<500; d++){}
            if(GPIOB->IDR & (1U<<7)){
                break;
            }
        }

        // manual STOP: SCL high while SDA 0 -> 1
        GPIOB->BSRR = (1U<<22);
        for(volatile uint32_t d=0; d<500; d++){}
        GPIOB->BSRR = (1U<<23);
        for(volatile uint32_t d=0; d<500; d++){}
        GPIOB->BSRR = (1U<<6);
        for(volatile uint32_t d=0; d<500; d++){}
        GPIOB->BSRR = (1U<<7);
        for(volatile uint32_t d=0; d<500; d++){}
    }

    if(!(GPIOB->IDR & (1U<<6)) || !(GPIOB->IDR & (1U<<7))){
        return I2C_ERR_BUSY;
    }
    return I2C_OK;
}

i2c_status_t I2C1_Init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;

    I2C1->CR1 &= ~I2C_CR1_PE; // PE=0 so runtime re-init recovery works

    if(I2C1_BusRecover() != I2C_OK){
        return I2C_ERR_BUSY;
    }

    GPIOB->MODER &= ~((3U<<12)|(3U<<14));
    GPIOB->MODER |= ((2U<<12)|(2U<<14));
    GPIOB->OTYPER |= ((1U<<6)|(1U<<7));
    GPIOB->OSPEEDR |= ((3U<<12)|(3U<<14));
    GPIOB->PUPDR &= ~((3U<<12)|(3U<<14));
    GPIOB->AFR[0] &= ~((0xFU<<24)|(0xFU<<28));
    GPIOB->AFR[0] |= ((4U<<24)|(4U<<28));

    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;

    // 100 kHz standard mode (PE=0)
    I2C1->CR2 = I2C1_APB1_MHZ;
    I2C1->CCR = I2C1_APB1_MHZ * 5U;    // f_PCLK1 / (2 * 100 kHz)
    I2C1->TRISE = I2C1_APB1_MHZ + 1U;  // (1000 ns / T_PCLK1) + 1

    I2C1->CR1 |= I2C_CR1_PE;
    return I2C_OK;
}

i2c_status_t I2C1_WriteReg(uint8_t dev_addr, uint8_t reg_addr, uint8_t data)
{
    uint32_t timeout=I2C1_TIMEOUT;
    while((I2C1->SR2 & I2C_SR2_BUSY) || (I2C1->CR1 & I2C_CR1_STOP)){
        timeout--;
        if(timeout==0){
            return I2C_ERR_BUSY;
        }
    }

    // clear leftover error flags
    I2C1->SR1 &= ~(I2C_SR1_OVR | I2C_SR1_AF | I2C_SR1_ARLO | I2C_SR1_BERR);

    I2C1->CR1 |= I2C_CR1_START;
    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_SB)){
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }

    I2C1->DR = (uint8_t)(dev_addr<<1);
    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_ADDR)){
        if(I2C1->SR1 & I2C_SR1_AF){
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_NACK;
        }
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }
    (void)I2C1->SR1; (void)I2C1->SR2;

    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_TXE)){
        if(I2C1->SR1 & I2C_SR1_AF){
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_NACK;
        }
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }
    I2C1->DR=reg_addr;

    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_TXE)){
        if(I2C1->SR1 & I2C_SR1_AF){
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_NACK;
        }
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }
    I2C1->DR=data;

    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_BTF)){
        if(I2C1->SR1 & I2C_SR1_AF){
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_NACK;
        }
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }

    I2C1->CR1 |= I2C_CR1_STOP;
    return I2C_OK;
}

i2c_status_t I2C1_ReadReg(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data)
{
    return I2C1_ReadMulti(dev_addr, reg_addr, data, 1U);
}

i2c_status_t I2C1_ReadMulti(uint8_t dev_addr, uint8_t reg_addr, uint8_t *buf, uint16_t len)
{
    if((buf == 0) || (len == 0)){
        return I2C_ERR_PARAM;
    }

    uint32_t timeout=I2C1_TIMEOUT;
    while((I2C1->SR2 & I2C_SR2_BUSY) || (I2C1->CR1 & I2C_CR1_STOP)){
        timeout--;
        if(timeout==0){
            return I2C_ERR_BUSY;
        }
    }

    I2C1->SR1 &= ~(I2C_SR1_OVR | I2C_SR1_AF | I2C_SR1_ARLO | I2C_SR1_BERR);
    I2C1->CR1 &= ~I2C_CR1_POS; // keep POS=0 before start

    // phase 1: write reg pointer (no STOP)
    I2C1->CR1 |= I2C_CR1_START;
    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_SB)){
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }

    I2C1->DR = (uint8_t)(dev_addr<<1);
    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_ADDR)){
        if(I2C1->SR1 & I2C_SR1_AF){
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_NACK;
        }
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }
    (void)I2C1->SR1; (void)I2C1->SR2;

    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_TXE)){
        if(I2C1->SR1 & I2C_SR1_AF){
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_NACK;
        }
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }
    I2C1->DR=reg_addr;

    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_BTF)){
        if(I2C1->SR1 & I2C_SR1_AF){
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_NACK;
        }
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }

    // phase 2: repeated START + read addr
    I2C1->CR1 |= I2C_CR1_ACK;
    I2C1->CR1 |= I2C_CR1_START;
    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_SB)){
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }

    I2C1->DR = (uint8_t)((dev_addr<<1) | 1U);
    timeout=I2C1_TIMEOUT;
    while(!(I2C1->SR1 & I2C_SR1_ADDR)){
        if(I2C1->SR1 & I2C_SR1_AF){
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_NACK;
        }
        timeout--;
        if(timeout==0){
            I2C1->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_TIMEOUT;
        }
    }

    // phase 3: read based on len
    if(len == 1){
        __disable_irq();
        I2C1->CR1 &= ~I2C_CR1_ACK;
        (void)I2C1->SR1; (void)I2C1->SR2;
        I2C1->CR1 |= I2C_CR1_STOP;
        __enable_irq();

        timeout=I2C1_TIMEOUT;
        while(!(I2C1->SR1 & I2C_SR1_RXNE)){
            timeout--;
            if(timeout==0){
                I2C1->CR1 |= I2C_CR1_ACK;
                return I2C_ERR_TIMEOUT;
            }
        }
        buf[0]=(uint8_t)(I2C1->DR);
        I2C1->CR1 |= I2C_CR1_ACK;
        return I2C_OK;
    }
    else if(len == 2){
        __disable_irq();
        I2C1->CR1 |= I2C_CR1_POS;
        I2C1->CR1 &= ~I2C_CR1_ACK;
        (void)I2C1->SR1; (void)I2C1->SR2;
        __enable_irq();

        timeout=I2C1_TIMEOUT;
        while(!(I2C1->SR1 & I2C_SR1_BTF)){
            timeout--;
            if(timeout==0){
                I2C1->CR1 |= I2C_CR1_STOP;
                I2C1->CR1 &= ~I2C_CR1_POS;
                I2C1->CR1 |= I2C_CR1_ACK;
                return I2C_ERR_TIMEOUT;
            }
        }
        I2C1->CR1 |= I2C_CR1_STOP;
        buf[0]=(uint8_t)(I2C1->DR);
        buf[1]=(uint8_t)(I2C1->DR);
        I2C1->CR1 &= ~I2C_CR1_POS;
        I2C1->CR1 |= I2C_CR1_ACK;
        return I2C_OK;
    }
    else{
        (void)I2C1->SR1; (void)I2C1->SR2;

        uint16_t i=0;
        while(len > 3){
            timeout=I2C1_TIMEOUT;
            while(!(I2C1->SR1 & I2C_SR1_RXNE)){
                timeout--;
                if(timeout==0){
                    I2C1->CR1 |= (I2C_CR1_STOP | I2C_CR1_ACK);
                    return I2C_ERR_TIMEOUT;
                }
            }
            buf[i++]=(uint8_t)(I2C1->DR);
            len--;
        }

        // BTF#1: N-2 in DR, N-1 in shift reg
        timeout=I2C1_TIMEOUT;
        while(!(I2C1->SR1 & I2C_SR1_BTF)){
            timeout--;
            if(timeout==0){
                I2C1->CR1 |= (I2C_CR1_STOP | I2C_CR1_ACK);
                return I2C_ERR_TIMEOUT;
            }
        }
        I2C1->CR1 &= ~I2C_CR1_ACK;
        buf[i++]=(uint8_t)(I2C1->DR);

        // BTF#2: N-1 in DR, N in shift reg
        timeout=I2C1_TIMEOUT;
        while(!(I2C1->SR1 & I2C_SR1_BTF)){
            timeout--;
            if(timeout==0){
                I2C1->CR1 |= (I2C_CR1_STOP | I2C_CR1_ACK);
                return I2C_ERR_TIMEOUT;
            }
        }
        I2C1->CR1 |= I2C_CR1_STOP;
        buf[i++]=(uint8_t)(I2C1->DR);

        timeout=I2C1_TIMEOUT;
        while(!(I2C1->SR1 & I2C_SR1_RXNE)){
            timeout--;
            if(timeout==0){
                I2C1->CR1 |= I2C_CR1_ACK;
                return I2C_ERR_TIMEOUT;
            }
        }
        buf[i]=(uint8_t)(I2C1->DR);
        I2C1->CR1 |= I2C_CR1_ACK;
        return I2C_OK;
    }
}