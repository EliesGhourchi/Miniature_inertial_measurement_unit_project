//定义统一的传感器数据，simulation.c 和 bmi160.c 都会生成 IMU_Sample 类型的数据。
//attitude.c 只接收这个类型，不需要关心数据来自哪里。
//这就保证了：PC 仿真和 STM32 实物使用同一个姿态计算函数。
#ifndef IMU_TYPES_H
#define IMU_TYPES_H

/* Convention de donnees partagee entre PC et STM32. */
typedef struct {
    float ax, ay, az;  /* acceleration en g */
    float gx, gy, gz;  /* vitesse angulaire en deg/s */
} IMU_Sample;

#endif
