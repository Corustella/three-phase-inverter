#ifndef PHASE_RECURRENCE_H
#define PHASE_RECURRENCE_H

#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float sin_value;
    float cos_value;
    float sin_step;
    float cos_step;
    float sample_time_s;
    uint16_t renorm_count;
    uint16_t renorm_period;
} PhaseRecurrence;

bool PhaseRecurrence_Init(PhaseRecurrence *phase,
                          float frequency_hz,
                          float sample_time_s,
                          float initial_angle_rad);
bool PhaseRecurrence_SetFrequency(PhaseRecurrence *phase, float frequency_hz);
bool PhaseRecurrence_SetAngle(PhaseRecurrence *phase, float angle_rad);
void PhaseRecurrence_Reset(PhaseRecurrence *phase);
void PhaseRecurrence_Step(PhaseRecurrence *phase);
ThreePhase PhaseRecurrence_GetThreePhase(const PhaseRecurrence *phase,
                                         float peak);

#ifdef __cplusplus
}
#endif

#endif
