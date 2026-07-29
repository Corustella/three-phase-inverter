#ifndef RECTIFIER_PWM_H
#define RECTIFIER_PWM_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float duty_a;
    float duty_b;
    float modulation;
    bool saturated;
    bool valid;
} RectifierPwmOutput;

void RectifierPwm_SetNeutral(RectifierPwmOutput *out);
bool RectifierPwm_Generate(float modulation,
                           float duty_min,
                           float duty_max,
                           RectifierPwmOutput *out);

#ifdef __cplusplus
}
#endif

#endif
