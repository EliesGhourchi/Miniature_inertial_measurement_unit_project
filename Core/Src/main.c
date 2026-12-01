#include "main.h"
#include "bmi160_test.h"

int main(void)
{
    HAL_Init();
    bmi160_test_init();

    for (;;) {
        bmi160_test_step();
    }
}
