#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>
#include "imu_types.h"

//定义滤波器结构体
typedef struct {
    float roll_deg;//当前计算的横滚角度
    float pitch_deg;//当前计算的俯仰角度
    bool initialized;//滤波器是否已初始化
} AttitudeFilter;

/* Remise a zero de l'etat d'un seul capteur. */
void attitude_reset(AttitudeFilter *filter);

/* Angles issus de l'accelerometre, en degres. true si donnees valides. */
bool attitude_from_accel(const IMU_Sample *sample,
                         float *roll_deg, float *pitch_deg);

/* Fusion gyro + accel. dt_s est le temps reel entre deux echantillons.
   alpha est compris entre 0 et 1 (par exemple 0.98).
   Le modele d'integration gyro est une approximation mono-axe :
   ne pas l'utiliser sans adaptation pour des mouvements 3D couples. */
bool attitude_update(AttitudeFilter *filter, const IMU_Sample *sample,
                     float dt_s, float alpha);

#endif
