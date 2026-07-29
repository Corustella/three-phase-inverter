#ifndef NOTCH_FILTER_H
#define NOTCH_FILTER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
    float s1;
    float s2;
    bool enabled;
} NotchFilter;

bool NotchFilter_Init(NotchFilter *notch,
                      float center_rad_s,
                      float zero_damping,
                      float pole_damping,
                      float sample_time_s);
void NotchFilter_Reset(NotchFilter *notch, float input);
float NotchFilter_Step(NotchFilter *notch, float input);

#ifdef __cplusplus
}
#endif

#endif
