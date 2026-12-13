#include "attitude.h"
#include <math.h>
#include <stdio.h>

#define TEST_DT 0.02f
#define TOLERANCE 0.05f

static int16_t AccelXForAngle(float degrees)
{
    return (int16_t)(sinf(degrees * 0.01745329252f) * ACC_LSB_PER_G);
}

static int16_t AccelZForAngle(float degrees)
{
    return (int16_t)(cosf(degrees * 0.01745329252f) * ACC_LSB_PER_G);
}

int main(void)
{
    Attitude_TypeDef attitude;

    Attitude_Init(&attitude);
    for (unsigned int i = 0U; i < 1000U; i++)
    {
        Attitude_Update(&attitude, AccelXForAngle(30.0f),
                        AccelZForAngle(30.0f), 0, TEST_DT);
    }

    printf("30-degree convergence: acc=%.2f, gyro=%.2f, fused=%.2f\n",
           attitude.acc_angle, attitude.gyro_angle, attitude.fused_angle);
    if (fabsf(attitude.fused_angle - 30.0f) > TOLERANCE)
    {
        return 1;
    }

    Attitude_Init(&attitude);
    for (unsigned int i = 0U; i < 1000U; i++)
    {
        Attitude_Update(&attitude, AccelXForAngle(179.0f),
                        AccelZForAngle(179.0f), 0, TEST_DT);
    }
    Attitude_Update(&attitude, AccelXForAngle(-179.0f),
                    AccelZForAngle(-179.0f), 0, TEST_DT);

    printf("wrap transition: fused=%.2f\n", attitude.fused_angle);
    if (attitude.fused_angle < 178.5f)
    {
        return 1;
    }

    return 0;
}
