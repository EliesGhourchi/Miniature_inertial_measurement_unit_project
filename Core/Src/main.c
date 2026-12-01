/* Test unitaire BMI160 - NUCLEO-F411RE.
 * I2C1 : PB6 (SCL), PB7 (SDA), 100 kHz, pull-up sur le bus.
 * USART2 : PA2 (TX), PA3 (RX), ST-LINK VCP a 115200 8N1.
 * Programme de test a conserver hors du projet lors d'une regeneration CubeMX.
 */

#include "main.h"
#include "attitude.h"
#include "bmi160.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !defined(HAL_I2C_MODULE_ENABLED) || !defined(HAL_UART_MODULE_ENABLED)
#error "Activer I2C1 et USART2 en mode HAL dans CubeMX."
#endif

#define BMI160_TIMEOUT_MS  20u
#define SAMPLE_PERIOD_MS   100u
#define RETRY_PERIOD_MS    1000u
#define ATTITUDE_ALPHA     0.98f

/* Ce fichier initialise son propre handle I2C au lieu d'attendre un hi2c1 externe. */
static I2C_HandleTypeDef bmi160_i2c;
UART_HandleTypeDef huart2;

BMI160_BusOps stm32_bmi160_bus_ops(void);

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

static bool connect_sensor(BMI160_Device *sensor, BMI160_BusOps bus)
{
    const uint8_t addresses[] = {BMI160_ADDR_VDD, BMI160_ADDR_GND};
    char line[80];

    for (size_t i = 0; i < sizeof addresses / sizeof addresses[0]; ++i) {
        const uint8_t address = addresses[i];
        const BMI160_Result result =
            bmi160_init(sensor, bus, &bmi160_i2c, address, BMI160_TIMEOUT_MS);
        if (result == BMI160_OK) {
            return true;
        }

        snprintf(line, sizeof line, "# Init 0x%02X: %d\r\n",
                 (unsigned)address, (int)result);
        serial_write(line);
    }

    return false;
}

static void print_attitude(const AttitudeFilter *filter)
{
    char line[96];
    char roll_text[24];
    char pitch_text[24];

    const long roll_cdeg = lroundf(filter->roll_deg * 100.0f);
    const long pitch_cdeg = lroundf(filter->pitch_deg * 100.0f);
    const long roll_abs = labs(roll_cdeg);
    const long pitch_abs = labs(pitch_cdeg);

    snprintf(roll_text, sizeof roll_text, "%s%ld,%02ld",
             roll_cdeg < 0 ? "-" : "", roll_abs / 100, roll_abs % 100);

    snprintf(pitch_text, sizeof pitch_text, "%s%ld,%02ld",
             pitch_cdeg < 0 ? "-" : "", pitch_abs / 100, pitch_abs % 100);

    snprintf(line, sizeof line,
             "Roulis = %10s deg | Tangage = %10s deg\r\n",
             roll_text, pitch_text);

    serial_write(line);
}

int main(void)
{
    BMI160_Device sensor = {0};
    AttitudeFilter filter = {0};
    uint32_t previous_sample_at = 0u;

    /* L'horloge HSI de demarrage suffit pour ce test a 10 mesures/s. */
    HAL_Init();
    serial_init();
    bus_init();
    HAL_Delay(20u);

    const BMI160_BusOps bus = stm32_bmi160_bus_ops();

    for (;;) {
        if (!sensor.initialized && !connect_sensor(&sensor, bus)) {
            HAL_Delay(RETRY_PERIOD_MS);
            continue;
        }

        const uint32_t started_at = HAL_GetTick();
        IMU_Sample sample;
        const BMI160_Result result = bmi160_read(&sensor, &sample);
        if (result != BMI160_OK) {
            serial_write("# Erreur lecture BMI160, nouvelle tentative dans 1 s\r\n");
            sensor.initialized = false;
            attitude_reset(&filter);
            HAL_Delay(RETRY_PERIOD_MS);
            continue;
        }

        /* Au premier echantillon, le filtre s'initialise avec l'accelerometre. */
        const uint32_t sample_interval_ms = filter.initialized
            ? started_at - previous_sample_at : SAMPLE_PERIOD_MS;
        previous_sample_at = started_at;
        if (attitude_update(&filter, &sample, sample_interval_ms / 1000.0f,
                            ATTITUDE_ALPHA)) {
            print_attitude(&filter);
        } else {
            serial_write("# Erreur calcul de l'attitude\r\n");
            attitude_reset(&filter);
        }

        const uint32_t elapsed = HAL_GetTick() - started_at;
        if (elapsed < SAMPLE_PERIOD_MS) {
            HAL_Delay(SAMPLE_PERIOD_MS - elapsed);
        }
    }
}

void Error_Handler(void)
{
    __disable_irq();
    for (;;) {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
    Error_Handler();
}
#endif
