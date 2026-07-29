#ifndef SVPWM_H
#define SVPWM_H

#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float duty_a;
    float duty_b;
    float duty_c;
    float applied_scale;
    uint8_t sector;
    bool saturated;
    bool valid;
} SvpwmOutput;

void Svpwm_SetNeutral(SvpwmOutput *out);
bool Svpwm_Generate(float voltage_alpha,
                    float voltage_beta,
                    float dc_voltage,
                    float duty_min,
                    float duty_max,
                    SvpwmOutput *out);

#ifdef __cplusplus
}
#endif

#endif
