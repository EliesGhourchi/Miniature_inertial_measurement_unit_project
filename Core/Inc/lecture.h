/*
 * lecture.h
 *
 *  Created on: 10 déc. 2026
 *      Author: elghourchi
 */

#ifndef INC_LECTURE_H_
#define INC_LECTURE_H_
#include "bmi160.h"
#include "attitude.h"
#include "imu_types.h"
#include "vote.h"
#define timeout_ms 2

void initCapteurs(Capteur c[]);
void read_sensor(Capteur c[]);
void reinitCapteursExclus(Capteur c[]);

#endif /* INC_LECTURE_H_ */
