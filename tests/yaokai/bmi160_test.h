#ifndef BMI160_TEST_H
#define BMI160_TEST_H

/* Initialiser une fois apres HAL_Init(). */
void bmi160_test_init(void);

/* Effectuer une iteration du test, sortie serie incluse. */
void bmi160_test_step(void);

#endif
