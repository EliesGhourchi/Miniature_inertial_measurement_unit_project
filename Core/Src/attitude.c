//姿态计算与互补滤波
#include "attitude.h"
#include <math.h>

#include <stddef.h>
#define RAD_TO_DEG (180.0f / 3.14159265358979323846f)

/* Ramène un angle dans [-180, 180] degrés */
static float wrap180(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

//复位滤波器
void attitude_reset(AttitudeFilter *filter)
{
    if (filter != NULL) {
        filter->roll_deg = 0.0f;
        filter->pitch_deg = 0.0f;
        filter->initialized = false;
    }
}

//从加速度计数据计算姿态角
bool attitude_from_accel(const IMU_Sample *sample,
                         float *roll_deg, float *pitch_deg)
{
    if (sample == NULL || roll_deg == NULL || pitch_deg == NULL) return false;
    if (!isfinite(sample->ax) || !isfinite(sample->ay) ||
        !isfinite(sample->az)) return false;
    //a**2= ax**2+ay**2+az**2
    float norm2 = sample->ax * sample->ax +
                  sample->ay * sample->ay + sample->az * sample->az;
    if (!isfinite(norm2) || norm2 < 0.0025f) return false;

    *roll_deg = atan2f(sample->ay, sample->az) * RAD_TO_DEG;
    *pitch_deg = atan2f(-sample->ax,
                        sqrtf(sample->ay * sample->ay +
                              sample->az * sample->az)) * RAD_TO_DEG;
    return isfinite(*roll_deg) && isfinite(*pitch_deg);
}

//执行互补滤波
bool attitude_update(AttitudeFilter *filter, const IMU_Sample *sample,
                     float dt_s, float alpha)
{
    if (filter == NULL || sample == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f ||
        !isfinite(alpha) || alpha < 0.0f || alpha > 1.0f ||
        !isfinite(sample->gx) || !isfinite(sample->gy) ||
        !isfinite(sample->gz)) return false;

    float roll_acc, pitch_acc;
    if (!attitude_from_accel(sample, &roll_acc, &pitch_acc)) return false;

    if (!filter->initialized) {
        filter->roll_deg = roll_acc;
        filter->pitch_deg = pitch_acc;
        filter->initialized = true;
        return true;
    }

    /* Roulis : écart mesure/prédiction ramené dans [-180, 180] pour que le
       filtre prenne le chemin court au passage de +180 à -180 degrés. */
    float roll_pred = filter->roll_deg + sample->gx * dt_s;
    filter->roll_deg = wrap180(roll_pred + (1.0f - alpha) * wrap180(roll_acc - roll_pred));
    filter->pitch_deg = alpha * (filter->pitch_deg + sample->gy * dt_s)
                      + (1.0f - alpha) * pitch_acc;
    return isfinite(filter->roll_deg) && isfinite(filter->pitch_deg);
}
