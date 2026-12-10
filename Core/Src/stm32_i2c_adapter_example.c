/* EXEMPLE A COPIER dans un projet STM32CubeIDE, PAS compile sur PC.
   Necessite la HAL STM32F4 et des bus hi2c1/hi2c2/hi2c3 configures.
   ATTENTION : recover_bus est NULL ci-dessous ; pour satisfaire EF-07,
   implementer les 9 impulsions SCL + STOP + reinitialisation I2C
   selon les broches reelles et la configuration de la carte. */
#include "stm32f4xx_hal.h"
#include "bmi160.h"

static int stm32_read(void *context, uint8_t address7, uint8_t reg,
                      uint8_t *buffer, size_t length, uint32_t timeout_ms)
{
    I2C_HandleTypeDef *bus = (I2C_HandleTypeDef *)context;
    return HAL_I2C_Mem_Read(bus, (uint16_t)(address7 << 1), reg,
                            I2C_MEMADD_SIZE_8BIT, buffer, (uint16_t)length,
                            timeout_ms) == HAL_OK ? 0 : -1;
}

static int stm32_write(void *context, uint8_t address7, uint8_t reg,
                       uint8_t value, uint32_t timeout_ms)
{
    I2C_HandleTypeDef *bus = (I2C_HandleTypeDef *)context;
    return HAL_I2C_Mem_Write(bus, (uint16_t)(address7 << 1), reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1u,
                             timeout_ms) == HAL_OK ? 0 : -1;
}

static void stm32_delay(void *context, uint32_t delay_ms)
{
    (void)context;
    HAL_Delay(delay_ms);
}

BMI160_BusOps stm32_bmi160_bus_ops(void)
{
    BMI160_BusOps ops = {
        .read = stm32_read,
        .write = stm32_write,
        .delay_ms = stm32_delay,
        .recover_bus = NULL /* TODO : adapter aux broches SCL/SDA reelles */
    };
    return ops;
}
