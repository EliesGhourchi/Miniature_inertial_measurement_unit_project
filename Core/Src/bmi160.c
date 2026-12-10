#include "bmi160.h"

/* BMI160 register map -- Bosch datasheet */
#define REG_CHIP_ID    0x00u
#define REG_DATA_GYR_X 0x0Cu
#define REG_ACC_CONF   0x40u
#define REG_ACC_RANGE  0x41u
#define REG_GYR_CONF   0x42u
#define REG_GYR_RANGE  0x43u
#define REG_CMD        0x7Eu

static BMI160_Result read_bytes(BMI160_Device *d, uint8_t reg,
                                uint8_t *buf, size_t len)
{
    if (d->bus.read(d->context, d->address7, reg, buf,
                    len, d->timeout_ms) == 0) return BMI160_OK;
    if (d->bus.recover_bus != NULL) (void)d->bus.recover_bus(d->context);
    return BMI160_ERR_BUS;
}

static BMI160_Result write_reg(BMI160_Device *d, uint8_t reg, uint8_t value)
{
    if (d->bus.write(d->context, d->address7, reg,
                     value, d->timeout_ms) == 0) return BMI160_OK;
    if (d->bus.recover_bus != NULL) (void)d->bus.recover_bus(d->context);
    return BMI160_ERR_BUS;
}

//initializes the BMI160 device with default settings: accel +/-2g, gyro +/-250 dps, 100Hz.
BMI160_Result bmi160_init(BMI160_Device *device, BMI160_BusOps bus,
                           void *context, uint8_t address7,
                           uint32_t timeout_ms)
{
    if (device == NULL || bus.read == NULL || bus.write == NULL ||
        bus.delay_ms == NULL || timeout_ms == 0 ||
        (address7 != BMI160_ADDR_GND && address7 != BMI160_ADDR_VDD))
        return BMI160_ERR_PARAM;

    device->bus = bus;
    device->context = context;
    device->address7 = address7;
    device->timeout_ms = timeout_ms;
    device->initialized = false;

    uint8_t chip_id = 0;
    BMI160_Result result = read_bytes(device, REG_CHIP_ID, &chip_id, 1);
    if (result != BMI160_OK) return result;
    if (chip_id != BMI160_CHIP_ID) return BMI160_ERR_CHIP_ID;

    result = write_reg(device, REG_CMD, 0xB6u);   /* soft reset */
    if (result != BMI160_OK) return result;
    bus.delay_ms(context, 10);

    result = write_reg(device, REG_CMD, 0x11u);   /* accel normal */
    if (result != BMI160_OK) return result;
    bus.delay_ms(context, 5);

    result = write_reg(device, REG_CMD, 0x15u);   /* gyro normal */
    if (result != BMI160_OK) return result;
    bus.delay_ms(context, 80);

    result = write_reg(device, REG_ACC_CONF, 0x28u); /* 100Hz, normal BW */
    if (result != BMI160_OK) return result;
    result = write_reg(device, REG_ACC_RANGE, 0x03u); /* +/-2g */
    if (result != BMI160_OK) return result;
    result = write_reg(device, REG_GYR_CONF, 0x28u); /* 100Hz, normal BW */
    if (result != BMI160_OK) return result;
    result = write_reg(device, REG_GYR_RANGE, 0x03u); /* +/-250 dps */
    if (result != BMI160_OK) return result;

    bus.delay_ms(context, 10);
    device->initialized = true;
    return BMI160_OK;
}

static int16_t little_endian_i16(const uint8_t *p)
{
    uint16_t value = (uint16_t)p[0] | ((uint16_t)p[1] << 8);//p[0]是低字节，p[1]是高字节
    return (value <= 32767u) ? (int16_t)value
                            : (int16_t)((int32_t)value - 65536);
}

void bmi160_decode_raw(const uint8_t raw[12], IMU_Sample *out)
{
    if (raw == NULL || out == NULL) return;
    /* 16 bits, +/-250dps -> 250/32768 dps/LSB.
       16 bits, +/-2g -> 2/32768 g/LSB. */
    const float gyro_scale = 250.0f / 32768.0f;
    const float acc_scale = 2.0f / 32768.0f;

    out->gx = little_endian_i16(&raw[0]) * gyro_scale;
    out->gy = little_endian_i16(&raw[2]) * gyro_scale;
    out->gz = little_endian_i16(&raw[4]) * gyro_scale;
    out->ax = little_endian_i16(&raw[6]) * acc_scale;
    out->ay = little_endian_i16(&raw[8]) * acc_scale;
    out->az = little_endian_i16(&raw[10]) * acc_scale;
}

BMI160_Result bmi160_read(BMI160_Device *device, IMU_Sample *out)
{
    if (device == NULL || out == NULL) return BMI160_ERR_PARAM;
    if (!device->initialized) return BMI160_ERR_NOT_READY;

    uint8_t raw[12];
    BMI160_Result result = read_bytes(device, REG_DATA_GYR_X, raw, 12);
    if (result != BMI160_OK) return result;
    bmi160_decode_raw(raw, out);
    return BMI160_OK;
}
