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

extern IWDG_HandleTypeDef hiwdg;

/* Attente qui rafraichit le watchdog s'il tourne deja : bmi160_init attend
   ~105 ms, plus que le watchdog (100 ms), quand on reinitialise en marche. */
static void stm32_delay(void *context, uint32_t delay_ms)
{
    (void)context;
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < delay_ms) {
        if (hiwdg.Instance != NULL) HAL_IWDG_Refresh(&hiwdg);
    }
}

static void attente_us(uint32_t us)
{
    volatile uint32_t n = us * (SystemCoreClock / 4000000u);
    while (n--) { }
}

/* EF-07 : deblocage du bus. Un BMI160 interrompu en pleine lecture peut garder
   SDA a 0 ; un reset de la carte ne suffit pas (le capteur reste alimente).
   On repasse SCL/SDA en GPIO, 9 impulsions SCL, un STOP, puis reinit I2C. */
static int stm32_recover_bus(void *context)
{
    I2C_HandleTypeDef *bus = (I2C_HandleTypeDef *)context;
    GPIO_TypeDef *scl_port, *sda_port;
    uint16_t scl_pin, sda_pin;

    if (bus->Instance == I2C1)      { scl_port = GPIOB; scl_pin = GPIO_PIN_8;  sda_port = GPIOB; sda_pin = GPIO_PIN_9; }
    else if (bus->Instance == I2C2) { scl_port = GPIOB; scl_pin = GPIO_PIN_10; sda_port = GPIOB; sda_pin = GPIO_PIN_3; }
    else if (bus->Instance == I2C3) { scl_port = GPIOA; scl_pin = GPIO_PIN_8;  sda_port = GPIOB; sda_pin = GPIO_PIN_4; }
    else return -1;

    HAL_I2C_DeInit(bus);

    GPIO_InitTypeDef g = {0};
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_SET);
    g.Pin = scl_pin; HAL_GPIO_Init(scl_port, &g);
    g.Pin = sda_pin; HAL_GPIO_Init(sda_port, &g);
    attente_us(5);

    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(sda_port, sda_pin) == GPIO_PIN_RESET; i++) {
        HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_RESET); attente_us(5);
        HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);   attente_us(5);
    }
    /* STOP : SDA monte pendant que SCL est haut */
    HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_RESET); attente_us(5);
    HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_RESET); attente_us(5);
    HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);   attente_us(5);
    HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_SET);   attente_us(5);

    /* HAL_I2C_Init remet les broches en I2C (MspInit) et fait un SWRST */
    return (HAL_I2C_Init(bus) == HAL_OK) ? 0 : -1;
}

BMI160_BusOps stm32_bmi160_bus_ops(void)
{
    BMI160_BusOps ops = {
        .read = stm32_read,
        .write = stm32_write,
        .delay_ms = stm32_delay,
        .recover_bus = stm32_recover_bus
    };
    return ops;
}
