/* Mesure de trois BMI160 sur NUCLEO-F411RE.
 * I2C1 : PB6/PB7, I2C2 : PB10/PB9, I2C3 : PA8/PC9 (SCL/SDA).
 * USART2 : ST-LINK VCP a 115200 8N1.
 */

#include "main.h"
#include "bmi160_test.h"
#include "attitude.h"
#include "bmi160.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !defined(HAL_I2C_MODULE_ENABLED) || !defined(HAL_UART_MODULE_ENABLED)
#error "Activer I2C1, I2C2, I2C3 et USART2 en mode HAL dans CubeMX."
#endif

#define BMI160_TIMEOUT_MS  20u
#define SAMPLE_PERIOD_MS   100u
#define RETRY_PERIOD_MS    1000u
#define ATTITUDE_ALPHA     0.9f

typedef enum {
    SENSOR_INIT_ERROR,
    SENSOR_READ_ERROR,
    SENSOR_ANGLE_ERROR,
    SENSOR_OK
} SensorStatus;

typedef struct {
    I2C_HandleTypeDef i2c;
    BMI160_Device device;
    AttitudeFilter filter;
    uint32_t previous_sample_at;
    uint32_t retry_started_at;
    bool bus_ready;
    SensorStatus status;
} Sensor;

static I2C_TypeDef *const i2c_instances[] = {I2C1, I2C2, I2C3};
#define SENSOR_COUNT (sizeof i2c_instances / sizeof i2c_instances[0])
static Sensor sensors[SENSOR_COUNT];
static BMI160_BusOps bus_ops;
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

static bool bus_init(I2C_HandleTypeDef *i2c)
{
    /* HAL_I2C_MspInit configure les broches et l'horloge de chaque bus. */
    i2c->Init.ClockSpeed = 100000u;
    i2c->Init.DutyCycle = I2C_DUTYCYCLE_2;
    i2c->Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    i2c->Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    i2c->Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    i2c->Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    return HAL_I2C_Init(i2c) == HAL_OK;
}

static void connect_sensor(Sensor *sensor, unsigned number)
{
    char line[96];

    sensor->status = SENSOR_INIT_ERROR;
    if (!sensor->bus_ready) {
        sensor->bus_ready = bus_init(&sensor->i2c);
        if (!sensor->bus_ready) {
            snprintf(line, sizeof line, "# IMU%u (I2C%u) HAL_I2C_Init: erreur\r\n",
                     number, number);
            serial_write(line);
            sensor->retry_started_at = HAL_GetTick();
            return;
        }
    }

    BMI160_Result result = bmi160_init(&sensor->device, bus_ops, &sensor->i2c,
                                      BMI160_ADDR_VDD, BMI160_TIMEOUT_MS);
    if (result != BMI160_OK) {
        result = bmi160_init(&sensor->device, bus_ops, &sensor->i2c,
                             BMI160_ADDR_GND, BMI160_TIMEOUT_MS);
    }

    if (result == BMI160_OK) {
        snprintf(line, sizeof line, "# IMU%u (I2C%u) OK, adresse 0x%02X\r\n",
                 number, number, (unsigned)sensor->device.address7);
    } else {
        snprintf(line, sizeof line,
                 "# IMU%u (I2C%u) INIT_ERR 0x69/0x68 (%d)\r\n",
                 number, number, (int)result);
    }
    serial_write(line);
    sensor->retry_started_at = HAL_GetTick();
}

static void read_sensor(Sensor *sensor)
{
    if (!sensor->device.initialized) {
        return;
    }

    const uint32_t started_at = HAL_GetTick();
    IMU_Sample sample;
    if (bmi160_read(&sensor->device, &sample) != BMI160_OK) {
        sensor->device.initialized = false;
        sensor->status = SENSOR_READ_ERROR;
        sensor->retry_started_at = HAL_GetTick();
        attitude_reset(&sensor->filter);
        return;
    }

    const uint32_t interval_ms = sensor->filter.initialized
        ? started_at - sensor->previous_sample_at : SAMPLE_PERIOD_MS;
    sensor->previous_sample_at = started_at;
    if (!attitude_update(&sensor->filter, &sample, interval_ms / 1000.0f,
                         ATTITUDE_ALPHA)) {
        sensor->status = SENSOR_ANGLE_ERROR;
        attitude_reset(&sensor->filter);
        return;
    }
    sensor->status = SENSOR_OK;
}

static void format_angle(char *text, size_t capacity, float angle_deg)
{
    const long scaled = lroundf(angle_deg * 100.0f);
    const long magnitude = labs(scaled);
    snprintf(text, capacity, "%s%ld,%02ld", scaled < 0 ? "-" : "",
             magnitude / 100L, magnitude % 100L);
}

static void print_reading(const Sensor *sensor, unsigned number)
{
    static const char *const errors[] = {
        [SENSOR_INIT_ERROR] = "INIT_ERR",
        [SENSOR_READ_ERROR] = "READ_ERR",
        [SENSOR_ANGLE_ERROR] = "ANGLE_ERR"
    };
    char line[96];
    if (sensor->status == SENSOR_OK) {
        char roll[24], pitch[24];
        format_angle(roll, sizeof roll, sensor->filter.roll_deg);
        format_angle(pitch, sizeof pitch, sensor->filter.pitch_deg);
        snprintf(line, sizeof line,
                 "IMU%u (I2C%u) | Roulis = %10s deg | Tangage = %10s deg\r\n",
                 number, number, roll, pitch);
    } else {
        snprintf(line, sizeof line, "IMU%u (I2C%u) | %s\r\n",
                 number, number, errors[sensor->status]);
    }
    serial_write(line);
}

void bmi160_test_init(void)
{
    serial_init();
    serial_write("# Trois BMI160 sur I2C1, I2C2 et I2C3\r\n");
    HAL_Delay(20u);
    bus_ops = stm32_bmi160_bus_ops();

    for (size_t i = 0; i < SENSOR_COUNT; ++i) {
        sensors[i].i2c.Instance = i2c_instances[i];
        connect_sensor(&sensors[i], (unsigned)i + 1u);
    }
}

void bmi160_test_step(void)
{
    const uint32_t started_at = HAL_GetTick();
    for (size_t i = 0; i < SENSOR_COUNT; ++i) {
        read_sensor(&sensors[i]);
    }
    for (size_t i = 0; i < SENSOR_COUNT; ++i) {
        print_reading(&sensors[i], (unsigned)i + 1u);
    }

    /* Un capteur hors service est relance apres les mesures des autres bus. */
    for (size_t i = 0; i < SENSOR_COUNT; ++i) {
        Sensor *sensor = &sensors[i];
        if (!sensor->device.initialized &&
            HAL_GetTick() - sensor->retry_started_at >= RETRY_PERIOD_MS) {
            connect_sensor(sensor, (unsigned)i + 1u);
            break;
        }
    }

    const uint32_t elapsed = HAL_GetTick() - started_at;
    if (elapsed < SAMPLE_PERIOD_MS) {
        HAL_Delay(SAMPLE_PERIOD_MS - elapsed);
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
