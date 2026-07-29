#ifndef QPR_CONTROLLER_H
#define QPR_CONTROLLER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float kp;
    float b0;
    float b2;
    float a1;
    float a2;
    float out_min;
    float out_max;
    float e1;
    float e2;
    float y1;
    float y2;
} QprController;

bool QprController_Init(QprController *qpr,
                        float kp,
                        float kr,
                        float resonance_rad_s,
                        float bandwidth_rad_s,
                        float sample_time_s,
                        float out_min,
                        float out_max);
void QprController_Reset(QprController *qpr);
float QprController_Step(QprController *qpr, float error);
void QprController_TrackOutput(QprController *qpr,
                               float error,
                               float applied_output);

#ifdef __cplusplus
}
#endif

#endif
