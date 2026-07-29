#ifndef INVERTER_CONTROL_H
#define INVERTER_CONTROL_H

#include "measurement.h"
#include "phase_recurrence.h"
#include "qpr_controller.h"
#include "svpwm.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float sample_time_s;
    float output_frequency_hz;
    float voltage_rms_max;
    float reference_slew_v_per_s;
    float feedforward_gain;
    float voltage_qpr_kp;
    float voltage_qpr_kr;
    float voltage_qpr_bandwidth_rad_s;
    float current_reference_limit_a;
    float current_qpr_kp;
    float current_qpr_kr;
    float current_qpr_bandwidth_rad_s;
    float command_limit_v;
    float dc_voltage_min_v;
    float duty_min;
    float duty_max;
} InverterControlConfig;

typedef struct
{
    PhaseRecurrence phase;
    QprController voltage_alpha_qpr;
    QprController voltage_beta_qpr;
    QprController current_alpha_qpr;
    QprController current_beta_qpr;
    InverterControlConfig cfg;
    float reference_rms;
    float reference_target_rms;
    bool initialized;
} InverterControl;

typedef struct
{
    SvpwmOutput pwm;
    AlphaBeta reference;
    AlphaBeta measured;
    AlphaBeta current_reference;
    AlphaBeta current_measured;
    AlphaBeta voltage_command;
    bool valid;
} InverterControlOutput;

bool InverterControl_Init(InverterControl *control,
                          const InverterControlConfig *cfg);
void InverterControl_Reset(InverterControl *control);
void InverterControl_SetReference(InverterControl *control,
                                  float voltage_rms);
bool InverterControl_SetFrequency(InverterControl *control,
                                  float frequency_hz);
bool InverterControl_Step(InverterControl *control,
                          const Measurements *measurement,
                          bool enabled,
                          InverterControlOutput *out);

#ifdef __cplusplus
}
#endif

#endif
