#include "main.h"
#include "bmi160_test.h"

int main(void)
{
    /* L'horloge HSI de demarrage suffit pour ce test a 10 mesures/s. */
    HAL_Init();
    bmi160_test_init();

    for (;;) {
        bmi160_test_step();
    }
}
