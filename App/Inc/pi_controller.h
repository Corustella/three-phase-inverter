#ifndef PI_CONTROLLER_H
#define PI_CONTROLLER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float kp;
    float ki;
    float kaw;
    float sample_time_s;
    float out_min;
    float out_max;
    float integrator;
    float error_prev;
} PiController;

bool PiController_Init(PiController *pi,
                       float kp,
                       float ki,
                       float kaw,
                       float sample_time_s,
                       float out_min,
                       float out_max);
void PiController_Reset(PiController *pi, float output);
float PiController_Step(PiController *pi, float error);

#ifdef __cplusplus
}
#endif

#endif
