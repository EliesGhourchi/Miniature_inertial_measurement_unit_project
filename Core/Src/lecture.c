/*
 * lecture.c
 *
 *  Created on: 10 déc. 2026
 *      Author: elghourchi
 */
#include "lecture.h"
#include <math.h>
#include "selftest.h"
#include "m3.h"

static SelftestState_t autotest[NBR_CAPTER];
static const SelftestConfig_t autotestCfg = SELFTEST_CONFIG_DEFAULT;
extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;
extern I2C_HandleTypeDef hi2c3;
BMI160_BusOps stm32_bmi160_bus_ops(void);
float tpsCycle = 0.01f;
float alphaFiltre = 0.99f;

/* Init d'un capteur : adresse 0x69 puis 0x68 ; un echec I2C declenche le
   deblocage du bus (recover_bus), d'ou le second essai. */
static bool initUnCapteur(Capteur *c){
	for(int essai = 0; essai < 2; essai++){
		if(bmi160_init(&c->device, stm32_bmi160_bus_ops(), c->bus, BMI160_ADDR_VDD, timeout_ms) == BMI160_OK) return true;
		if(bmi160_init(&c->device, stm32_bmi160_bus_ops(), c->bus, BMI160_ADDR_GND, timeout_ms) == BMI160_OK) return true;
	}
	return false;
}

/* Appui long : reinitialise les capteurs exclus (a appeler AVANT
   reintegrerCapteurs, qui efface les exclusions). */
void reinitCapteursExclus(Capteur c[]){
	for(int i = 0; i < NBR_CAPTER; i++){
		if(!c[i].exclu) continue;
		(void)initUnCapteur(&c[i]);
		attitude_reset(&c[i].filtre);
		selftest_init(&autotest[i], &autotestCfg);
	}
}

void initCapteurs(Capteur c[]){
	c[0].bus = &hi2c1;
	c[1].bus = &hi2c2;
	c[2].bus = &hi2c3;
	for(int i =0; i<NBR_CAPTER;i++){
		(void)initUnCapteur(&c[i]);
		attitude_reset(&c[i].filtre);
		selftest_init(&autotest[i], &autotestCfg);
	}
}

void read_sensor(Capteur c[]){
	IMU_Sample mesure;
	SelftestInput_t in;
	for (int i=0; i<NBR_CAPTER;i++){
		in.i2c_ok = c[i].device.initialized
		         && bmi160_read(&c[i].device, &mesure) == BMI160_OK;
		in.roll  = NAN;
		in.pitch = NAN;
		if(in.i2c_ok){
			in.raw[0]=mesure.ax; in.raw[1]=mesure.ay; in.raw[2]=mesure.az;
			in.raw[3]=mesure.gx; in.raw[4]=mesure.gy; in.raw[5]=mesure.gz;
			if(attitude_update(&c[i].filtre, &mesure, tpsCycle, alphaFiltre)){
				in.roll  = c[i].filtre.roll_deg;
				in.pitch = c[i].filtre.pitch_deg;
			}
		}
		/* Toujours repartir de l'angle filtré : tareCapteurs() soustrait la tare en place */
		c[i].angleRoulis  = c[i].filtre.roll_deg;
		c[i].angleTangage = c[i].filtre.pitch_deg;

		SelftestCause_t cause = selftest_check(&autotest[i], &in);
		c[i].validite = (cause == SELFTEST_OK);
		if(cause != SELFTEST_OK && !c[i].exclu){
			c[i].exclu = true;
			c[i].fault = m3_fault_from_selftest(cause);
		}
	}
}