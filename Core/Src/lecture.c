/*
 * lecture.c
 *
 *  Created on: 10 déc. 2026
 *      Author: elghourchi
 */
#include "lecture.h"
extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;
extern I2C_HandleTypeDef hi2c3;
BMI160_BusOps stm32_bmi160_bus_ops(void);
float tpsCycle = 0.01f;
float alphaFiltre = 0.99f;

void initCapteurs(Capteur c[]){
	c[0].bus = &hi2c1;
	c[1].bus = &hi2c2;
	c[2].bus = &hi2c3;
	for(int i =0; i<NBR_CAPTER;i++){
		if (bmi160_init(&c[i].device,stm32_bmi160_bus_ops(),c[i].bus ,BMI160_ADDR_VDD,timeout_ms)!=BMI160_OK){
			bmi160_init(&c[i].device,stm32_bmi160_bus_ops(),c[i].bus ,BMI160_ADDR_GND,timeout_ms);
		}
		attitude_reset(&c[i].filtre);
	}
}

void read_sensor(Capteur c[]){
	IMU_Sample mesure;
	for (int i=0; i<NBR_CAPTER;i++){
		if(c[i].device.initialized==false){
			c[i].validite=false;
		}else if(bmi160_read(&c[i].device, &mesure)!=BMI160_OK){
				c[i].validite=false;
		}else if(attitude_update(&c[i].filtre, &mesure, tpsCycle, alphaFiltre)==false){
			c[i].validite = false;
		}else{
			c[i].angleRoulis = c[i].filtre.roll_deg;
			c[i].angleTangage = c[i].filtre.pitch_deg;
			c[i].validite = true;
		}

	}
}
