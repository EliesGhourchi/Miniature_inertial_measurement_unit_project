#ifndef BMI160_H
#define BMI160_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "imu_types.h"

/* Adresse 7 bits : 0x68 si SDO=GND, 0x69 si SDO=VDDIO.
   SEN0250 DFRobot : adresse typique 0x69 par defaut. */
#define BMI160_ADDR_GND   0x68u
#define BMI160_ADDR_VDD   0x69u
#define BMI160_CHIP_ID    0xD1u

/* Un bus par capteur. L'adaptateur de plate-forme applique un timeout
   a CHAQUE transfert. Les callbacks retournent 0 en cas de succes. */
typedef struct {
    int (*read)(void *ctx, uint8_t address7, uint8_t reg,
                uint8_t *data, size_t length, uint32_t timeout_ms);
    int (*write)(void *ctx, uint8_t address7, uint8_t reg,
                 uint8_t value, uint32_t timeout_ms);
    void (*delay_ms)(void *ctx, uint32_t milliseconds);
    /* Important : sur STM32 ce callback doit generer 9 impulsions SCL,
       puis reinitialiser le peripherique I2C. Il reste a implementer
       une fois le brochage definitif connu. */
    int (*recover_bus)(void *ctx);
} BMI160_BusOps;

//表示一个真实 BMI160
typedef struct {
    BMI160_BusOps bus;
    void *context;
    uint8_t address7;
    uint32_t timeout_ms;
    bool initialized;
} BMI160_Device;

typedef enum {
    BMI160_OK = 0,
    BMI160_ERR_PARAM = -1,
    BMI160_ERR_BUS = -2,
    BMI160_ERR_CHIP_ID = -3,
    BMI160_ERR_NOT_READY = -4
} BMI160_Result;

/* Configuration : accel +/-2g, gyro +/-250 dps, 100Hz.
   Les temporisations de mise sous tension ne doivent PAS etre
   executees dans la boucle d'echantillonnage. */
BMI160_Result bmi160_init(BMI160_Device *device, BMI160_BusOps bus,
                           void *context, uint8_t address7,
                           uint32_t timeout_ms);

/* Lit 12 octets 0x0C..0x17 (gyro X/Y/Z puis accel X/Y/Z), convertit
   en deg/s et g. Une erreur laisse *out inchange. */
BMI160_Result bmi160_read(BMI160_Device *device, IMU_Sample *out);

/* Testable sur PC avec des registres simules. */
void bmi160_decode_raw(const uint8_t raw[12], IMU_Sample *out);

#endif
