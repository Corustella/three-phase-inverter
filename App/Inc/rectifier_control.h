#ifndef RECTIFIER_CONTROL_H
#define RECTIFIER_CONTROL_H

#include "measurement.h"
#include "notch_filter.h"
#include "pi_controller.h"
#include "qpr_controller.h"
#include "rectifier_pwm.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float sample_time_s;
    float line_frequency_hz;
    uint16_t outer_loop_divider;
    float rms_filter_time_constant_s;
    float input_voltage_rms_min_v;
    float dc_voltage_max_v;
    float dc_reference_slew_v_per_s;
    float dc_ready_tolerance_v;
    uint16_t dc_ready_confirm_samples;
    float current_rms_max_a;
    float dc_pi_kp;
    float dc_pi_ki;
    float dc_pi_kaw;
    float current_qpr_kp;
    float current_qpr_kr;
    float current_qpr_bandwidth_rad_s;
    float inductor_voltage_limit_v;
    float dc_voltage_min_v;
    float current_reference_sign;
    float bridge_polarity;
    float notch_zero_damping;
    float notch_pole_damping;
    float duty_min;
    float duty_max;
} RectifierControlConfig;

typedef struct
{
    PiController dc_pi;
    QprController current_qpr;
    NotchFilter dc_notch;
    RectifierControlConfig cfg;
    float dc_reference_v;
    float dc_reference_target_v;
    float current_rms_a;
    float vin_square_sum;
    float vin_rms_v;
    float dc_voltage_filtered;
    uint16_t outer_count;
    bool soft_start_initialized;
    bool initialized;
} RectifierControl;

typedef struct
{
    RectifierPwmOutput pwm;
    float dc_voltage_filtered;
    float dc_voltage_reference;
    float input_voltage_rms;
    float current_reference;
    float bridge_voltage_command;
    bool valid;
} RectifierControlOutput;

bool RectifierControl_Init(RectifierControl *control,
                           const RectifierControlConfig *cfg);
void RectifierControl_Reset(RectifierControl *control);
void RectifierControl_SetDcReference(RectifierControl *control,
                                     float dc_voltage);
bool RectifierControl_Step(RectifierControl *control,
                           const Measurements *measurement,
                           bool enabled,
                           RectifierControlOutput *out);

#ifdef __cplusplus
}
#endif

#endif
