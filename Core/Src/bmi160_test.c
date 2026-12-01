/* Mesure de roulis et tangage avec un BMI160 - NUCLEO-F411RE.
 * I2C1 : PB6 (SCL), PB7 (SDA), 100 kHz, pull-up sur le bus.
 * USART2 : PA2 (TX), PA3 (RX), ST-LINK VCP a 115200 8N1.
 */

#include "main.h"
#include "bmi160_test.h"
#include "attitude.h"
#include "bmi160.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#if !defined(HAL_I2C_MODULE_ENABLED) || !defined(HAL_UART_MODULE_ENABLED)
#error "Activer I2C1 et USART2 en mode HAL dans CubeMX."
#endif

#define BMI160_TIMEOUT_MS  20u
#define SAMPLE_PERIOD_MS   100u
#define MAX_SAMPLE_GAP_MS  (3u * SAMPLE_PERIOD_MS)
#define RETRY_PERIOD_MS    1000u
#define ATTITUDE_ALPHA     0.98f

/* Ce fichier initialise son propre handle I2C au lieu d'attendre un hi2c1 externe. */
static I2C_HandleTypeDef bmi160_i2c;
static UART_HandleTypeDef huart2;

static int bus_read(void *context, uint8_t address7, uint8_t reg,
                    uint8_t *data, size_t length, uint32_t timeout_ms)
{
    return HAL_I2C_Mem_Read(context, (uint16_t)(address7 << 1), reg,
                            I2C_MEMADD_SIZE_8BIT, data, (uint16_t)length,
                            timeout_ms) == HAL_OK ? 0 : -1;
}

static int bus_write(void *context, uint8_t address7, uint8_t reg,
                     uint8_t value, uint32_t timeout_ms)
{
    return HAL_I2C_Mem_Write(context, (uint16_t)(address7 << 1), reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1u,
                             timeout_ms) == HAL_OK ? 0 : -1;
}

static void bus_delay(void *context, uint32_t milliseconds)
{
    (void)context;
    HAL_Delay(milliseconds);
}

static const BMI160_BusOps bmi160_bus = {
    .read = bus_read,
    .write = bus_write,
    .delay_ms = bus_delay
};

static void serial_write(const char *text)
{
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)text,
                           (uint16_t)strlen(text), 100u);
}

static void serial_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_2 | GPIO_PIN_3,
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_HIGH,
        .Alternate = GPIO_AF7_USART2
    };
    HAL_GPIO_Init(GPIOA, &pins);

    huart2.Instance = USART2;
    huart2.Init.BaudRate = 115200u;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        Error_Handler();
    }
}

static void bus_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_6 | GPIO_PIN_7,
        .Mode = GPIO_MODE_AF_OD,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_HIGH,
        .Alternate = GPIO_AF4_I2C1
    };
    HAL_GPIO_Init(GPIOB, &pins);

    bmi160_i2c.Instance = I2C1;
    bmi160_i2c.Init.ClockSpeed = 100000u;
    bmi160_i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
    bmi160_i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    bmi160_i2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    bmi160_i2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    bmi160_i2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    if (HAL_I2C_Init(&bmi160_i2c) != HAL_OK) {
        serial_write("# Erreur HAL_I2C_Init\r\n");
        Error_Handler();
    }
}

static bool connect_sensor(BMI160_Device *sensor)
{
    const uint8_t addresses[] = {BMI160_ADDR_VDD, BMI160_ADDR_GND};
    char line[80];

    for (size_t i = 0; i < sizeof addresses / sizeof addresses[0]; ++i) {
        const uint8_t address = addresses[i];
        const BMI160_Result result =
            bmi160_init(sensor, bmi160_bus, &bmi160_i2c, address, BMI160_TIMEOUT_MS);
        if (result == BMI160_OK) {
            snprintf(line, sizeof line, "# BMI160 OK addr=0x%02X\r\n",
                     (unsigned)address);
            serial_write(line);
            serial_write("ms,ax_mg,ay_mg,az_mg,gx_cdeg_s,gy_cdeg_s,gz_cdeg_s,"
                         "roll_cdeg,pitch_cdeg\r\n");
            return true;
        }

        snprintf(line, sizeof line, "# Init 0x%02X: %d\r\n",
                 (unsigned)address, (int)result);
        serial_write(line);
    }

    return false;
}

static void print_sample(uint32_t timestamp, const IMU_Sample *sample,
                         const AttitudeFilter *attitude)
{
    char line[112];
    char angles[32] = ","; /* Deux champs vides si l'attitude est invalide. */
    if (attitude->initialized) {
        snprintf(angles, sizeof angles, "%ld,%ld",
                 lroundf(attitude->roll_deg * 100.0f),
                 lroundf(attitude->pitch_deg * 100.0f));
    }

    /* Sortie entiere compatible avec printf sans prise en charge des flottants. */
    snprintf(line, sizeof line, "%lu,%ld,%ld,%ld,%ld,%ld,%ld,%s\r\n",
             (unsigned long)timestamp,
             (long)(sample->ax * 1000.0f), (long)(sample->ay * 1000.0f),
             (long)(sample->az * 1000.0f), (long)(sample->gx * 100.0f),
             (long)(sample->gy * 100.0f), (long)(sample->gz * 100.0f), angles);
    serial_write(line);
}

void bmi160_test_init(void)
{
    serial_init();
    serial_write("# Test BMI160 I2C1 PB6/PB7\r\n");
    bus_init();
    HAL_Delay(20u);
}

void bmi160_test_step(void)
{
    static BMI160_Device sensor;
    static AttitudeFilter attitude;
    static uint32_t previous_sample_tick;

    if (!sensor.initialized && !connect_sensor(&sensor)) {
        HAL_Delay(RETRY_PERIOD_MS);
        return;
    }

    const uint32_t started_at = HAL_GetTick();
    IMU_Sample sample;
    const BMI160_Result result = bmi160_read(&sensor, &sample);
    if (result != BMI160_OK) {
        serial_write("# Erreur lecture BMI160, nouvelle tentative dans 1 s\r\n");
        sensor.initialized = false;
        attitude_reset(&attitude);
        HAL_Delay(RETRY_PERIOD_MS);
        return;
    }

    /* Le premier echantillon initialise les angles sans integrer le gyro. */
    const uint32_t interval_ms = started_at - previous_sample_tick;
    if (interval_ms > MAX_SAMPLE_GAP_MS) {
        attitude_reset(&attitude);
    }
    const uint32_t dt_ms = attitude.initialized ? interval_ms : SAMPLE_PERIOD_MS;
    if (!attitude_update(&attitude, &sample, (float)dt_ms / 1000.0f,
                         ATTITUDE_ALPHA)) {
        attitude_reset(&attitude);
    }
    previous_sample_tick = started_at;
    print_sample(started_at, &sample, &attitude);
    const uint32_t elapsed = HAL_GetTick() - started_at;
    if (elapsed < SAMPLE_PERIOD_MS) {
        HAL_Delay(SAMPLE_PERIOD_MS - elapsed);
    }
}

/* Fonctions globales attendues par le projet STM32. */
//void Error_Handler(void)
//{
//    __disable_irq();
//    for (;;) {
//    }
//}
//
//#ifdef USE_FULL_ASSERT
//void assert_failed(uint8_t *file, uint32_t line)
//{
//    (void)file;
//    (void)line;
//    Error_Handler();
//}
//#endif
