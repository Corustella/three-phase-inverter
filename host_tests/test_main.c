#include "app_config.h"
#include "app_control.h"
#include "inverter_control.h"
#include "measurement.h"
#include "notch_filter.h"
#include "phase_recurrence.h"
#include "pi_controller.h"
#include "power_state.h"
#include "protection.h"
#include "qpr_controller.h"
#include "rectifier_control.h"
#include "rectifier_pwm.h"
#include "svpwm.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define TEST_NEAR(a, b, tol) (fabsf((a) - (b)) <= (tol))

static int g_failed;

#define TEST_CHECK(expr)                                                     \
    do                                                                       \
    {                                                                        \
        if (!(expr))                                                         \
        {                                                                    \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr);         \
            return false;                                                    \
        }                                                                    \
    } while (0)

static ChannelCalibration Test_Cal(float offset, float gain)
{
    ChannelCalibration cal;
    cal.offset_count = offset;
    cal.gain = gain;
    cal.raw_min = 0U;
    cal.raw_max = 4095U;
    return cal;
}

static bool Test_Measurement(void)
{
    MeasurementCalibration cal;
    AdcRawFrame raw = {0};
    Measurements m;
    AlphaBeta voltage;

    cal.iin = Test_Cal(100.0f, 0.1f);
    cal.vin = Test_Cal(100.0f, 1.0f);
    cal.ia = Test_Cal(100.0f, 1.0f);
    cal.ib = Test_Cal(100.0f, 1.0f);
    cal.vab = Test_Cal(100.0f, 1.0f);
    cal.vbc = Test_Cal(100.0f, 1.0f);
    cal.vdc = Test_Cal(0.0f, 0.1f);

    raw.iin = 110U;
    raw.vin = 150U;
    raw.ia = 110U;
    raw.ib = 120U;
    raw.vab = 130U;
    raw.vbc = 80U;
    raw.vdc = 1000U;
    raw.sequence = 7U;
    raw.valid = true;

    TEST_CHECK(Measurement_CalibrationValid(&cal));
    TEST_CHECK(Measurement_Convert(&cal, &raw, &m));
    TEST_CHECK(TEST_NEAR(m.iin, 1.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.ic, -30.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.vca, -10.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.va, 13.333333f, 1.0e-4f));
    TEST_CHECK(TEST_NEAR(m.vb, -16.666667f, 1.0e-4f));
    TEST_CHECK(TEST_NEAR(m.vc, 3.333333f, 1.0e-4f));
    TEST_CHECK(TEST_NEAR(m.vdc, 100.0f, 1.0e-6f));
    voltage = Measurement_VoltageAlphaBeta(&m);
    TEST_CHECK(TEST_NEAR(voltage.alpha, m.va, 1.0e-4f));
    TEST_CHECK(TEST_NEAR(voltage.beta,
                         APP_INV_SQRT3_F * (m.vb - m.vc),
                         1.0e-4f));

    raw.valid = false;
    TEST_CHECK(!Measurement_Convert(&cal, &raw, &m));
    TEST_CHECK(!m.valid);
    return true;
}

static bool Test_AdcRankMapping(void)
{
    uint32_t pair[4];
    AdcRawFrame raw;

    pair[0] = ((uint32_t)202U << 16) | 101U;
    pair[1] = ((uint32_t)404U << 16) | 303U;
    pair[2] = ((uint32_t)606U << 16) | 505U;
    pair[3] = ((uint32_t)203U << 16) | 707U;
    TEST_CHECK(Measurement_UnpackDualAdcPairs(pair, 99U, 9U, &raw));
    TEST_CHECK(raw.iin == 101U);
    TEST_CHECK(raw.vin == 202U);
    TEST_CHECK(raw.ib == 303U);
    TEST_CHECK(raw.ia == 404U);
    TEST_CHECK(raw.vab == 505U);
    TEST_CHECK(raw.vbc == 606U);
    TEST_CHECK(raw.vdc == 707U);
    TEST_CHECK(raw.vin_diag == 203U);
    TEST_CHECK(raw.sequence == 99U);

    pair[3] = ((uint32_t)212U << 16) | 707U;
    TEST_CHECK(!Measurement_UnpackDualAdcPairs(pair, 100U, 9U, &raw));
    TEST_CHECK(!raw.valid);
    return true;
}

static bool Test_InverterMeasurementPath(void)
{
    MeasurementCalibration cal = {0};
    uint32_t pair[4];
    AdcRawFrame raw;
    Measurements m;

    cal.ia = Test_Cal(100.0f, 1.0f);
    cal.ib = Test_Cal(100.0f, 1.0f);
    cal.vab = Test_Cal(100.0f, 1.0f);
    cal.vbc = Test_Cal(100.0f, 1.0f);

    TEST_CHECK(!Measurement_CalibrationValid(&cal));
    TEST_CHECK(Measurement_InverterCalibrationValid(&cal));

    pair[0] = ((uint32_t)4000U << 16) | 1U;
    pair[1] = ((uint32_t)120U << 16) | 110U;
    pair[2] = ((uint32_t)80U << 16) | 130U;
    pair[3] = UINT32_MAX;
    TEST_CHECK(Measurement_UnpackInverterAdcPairs(pair, 101U, &raw));
    TEST_CHECK(raw.valid);
    TEST_CHECK(raw.iin == 0U);
    TEST_CHECK(raw.vin == 0U);
    TEST_CHECK(raw.vdc == 0U);
    TEST_CHECK(raw.vin_diag == 0U);
    TEST_CHECK(Measurement_ConvertInverter(&cal, &raw, &m));
    TEST_CHECK(TEST_NEAR(m.iin, 0.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.vin, 0.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.ia, 20.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.ib, 10.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.ic, -30.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.vab, 30.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.vbc, -20.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(m.vdc, 0.0f, 1.0e-6f));
    TEST_CHECK(m.sequence == 101U);

    cal.vbc.gain = 0.0f;
    TEST_CHECK(!Measurement_InverterCalibrationValid(&cal));
    TEST_CHECK(!Measurement_ConvertInverter(&cal, &raw, &m));
    return true;
}

static bool Test_PhaseAtFrequency(float frequency_hz,
                                  unsigned int sample_count)
{
    PhaseRecurrence phase;
    ThreePhase abc;
    unsigned int i;
    float norm;

    TEST_CHECK(PhaseRecurrence_Init(&phase, frequency_hz,
                                    50.0e-6f, 0.0f));
    for (i = 0U; i < sample_count; i++)
    {
        PhaseRecurrence_Step(&phase);
    }

    norm = phase.sin_value * phase.sin_value
         + phase.cos_value * phase.cos_value;
    TEST_CHECK(TEST_NEAR(norm, 1.0f, 3.0e-5f));
    TEST_CHECK(TEST_NEAR(phase.sin_value, 0.0f, 3.0e-5f));
    TEST_CHECK(TEST_NEAR(phase.cos_value, 1.0f, 3.0e-5f));
    abc = PhaseRecurrence_GetThreePhase(&phase, 10.0f);
    TEST_CHECK(TEST_NEAR(abc.a, 0.0f, 3.0e-4f));
    TEST_CHECK(TEST_NEAR(abc.b, -8.660254f, 3.0e-4f));
    TEST_CHECK(TEST_NEAR(abc.c, 8.660254f, 3.0e-4f));
    return true;
}

static bool Test_PhaseRecurrence(void)
{
    PhaseRecurrence phase;
    ThreePhase abc;
    unsigned int i;
    float norm;

    TEST_CHECK(PhaseRecurrence_Init(&phase, 50.0f, 50.0e-6f, 0.0f));
    for (i = 0U; i < 400U; i++)
    {
        PhaseRecurrence_Step(&phase);
    }
    TEST_CHECK(TEST_NEAR(phase.sin_value, 0.0f, 2.0e-5f));
    TEST_CHECK(TEST_NEAR(phase.cos_value, 1.0f, 2.0e-5f));
    norm = phase.sin_value * phase.sin_value
         + phase.cos_value * phase.cos_value;
    TEST_CHECK(TEST_NEAR(norm, 1.0f, 2.0e-5f));

    abc = PhaseRecurrence_GetThreePhase(&phase, 10.0f);
    TEST_CHECK(TEST_NEAR(abc.a + abc.b + abc.c, 0.0f, 1.0e-5f));
    TEST_CHECK(TEST_NEAR(abc.a, 0.0f, 2.0e-4f));
    TEST_CHECK(TEST_NEAR(abc.b, -8.660254f, 2.0e-4f));
    TEST_CHECK(TEST_NEAR(abc.c, 8.660254f, 2.0e-4f));
    TEST_CHECK(Test_PhaseAtFrequency(60.0f, 1000U));
    TEST_CHECK(Test_PhaseAtFrequency(30.0f, 2000U));
    TEST_CHECK(!PhaseRecurrence_SetFrequency(&phase, 10000.0f));
    return true;
}

static bool Test_PiAntiWindup(void)
{
    PiController pi;
    float out = 0.0f;
    unsigned int i;

    TEST_CHECK(PiController_Init(&pi, 0.5f, 20.0f, 50.0f,
                                 1.0e-3f, -1.0f, 1.0f));
    for (i = 0U; i < 500U; i++)
    {
        out = PiController_Step(&pi, 10.0f);
        TEST_CHECK((out >= -1.0f) && (out <= 1.0f));
    }
    TEST_CHECK(TEST_NEAR(out, 1.0f, 1.0e-6f));
    for (i = 0U; i < 200U; i++)
    {
        out = PiController_Step(&pi, -1.0f);
    }
    TEST_CHECK(out < 0.0f);
    TEST_CHECK(fabsf(pi.integrator) <= 1.0f);
    return true;
}

static float Test_QprRms(float frequency_hz)
{
    QprController qpr;
    float sum = 0.0f;
    float input;
    float output;
    unsigned int i;
    unsigned int count = 0U;

    if (!QprController_Init(&qpr, 0.0f, 10.0f,
                            2.0f * APP_PI_F * 50.0f, 5.0f,
                            50.0e-6f, -100.0f, 100.0f))
    {
        return -1.0f;
    }

    for (i = 0U; i < 40000U; i++)
    {
        input = sinf(2.0f * APP_PI_F * frequency_hz
                   * 50.0e-6f * (float)i);
        output = QprController_Step(&qpr, input);
        if (i >= 20000U)
        {
            sum += output * output;
            count++;
        }
    }
    return sqrtf(sum / (float)count);
}

static bool Test_Qpr(void)
{
    float at_resonance = Test_QprRms(50.0f);
    float away = Test_QprRms(250.0f);
    QprController qpr;
    float output = 0.0f;
    unsigned int i;

    TEST_CHECK(at_resonance > 5.0f);
    TEST_CHECK(at_resonance > 8.0f * away);
    TEST_CHECK(QprController_Init(&qpr, 1.0f, 20.0f,
                                  2.0f * APP_PI_F * 50.0f, 5.0f,
                                  50.0e-6f, -100.0f, 100.0f));
    for (i = 0U; i < 2000U; i++)
    {
        (void)QprController_Step(&qpr, 5.0f);
        QprController_TrackOutput(&qpr, 5.0f, 0.0f);
    }
    for (i = 0U; i < 40000U; i++)
    {
        output = QprController_Step(&qpr, 0.0f);
        QprController_TrackOutput(&qpr, 0.0f, output);
    }
    TEST_CHECK(fabsf(output) < 0.1f);
    return true;
}

static float Test_NotchRms(float frequency_hz)
{
    NotchFilter notch;
    float sum = 0.0f;
    float input;
    float output;
    unsigned int i;
    unsigned int count = 0U;

    if (!NotchFilter_Init(&notch, 2.0f * APP_PI_F * 100.0f,
                          0.01f, 0.5f, 1.0e-3f))
    {
        return -1.0f;
    }
    for (i = 0U; i < 5000U; i++)
    {
        input = sinf(2.0f * APP_PI_F * frequency_hz
                   * 1.0e-3f * (float)i);
        output = NotchFilter_Step(&notch, input);
        if (i >= 3000U)
        {
            sum += output * output;
            count++;
        }
    }
    return sqrtf(sum / (float)count);
}

static bool Test_Notch(void)
{
    float center = Test_NotchRms(100.0f);
    float passband = Test_NotchRms(20.0f);

    TEST_CHECK(center < 0.05f);
    TEST_CHECK(passband > 0.5f);
    TEST_CHECK(center < 0.1f * passband);
    return true;
}

static bool Test_Modulation(void)
{
    SvpwmOutput sv;
    RectifierPwmOutput rect;

    TEST_CHECK(Svpwm_Generate(10.0f, 0.0f, 100.0f,
                              0.0f, 1.0f, &sv));
    TEST_CHECK(sv.sector == 1U);
    TEST_CHECK(TEST_NEAR((sv.duty_a - sv.duty_b) * 100.0f,
                         15.0f, 1.0e-4f));
    TEST_CHECK(TEST_NEAR(sv.duty_b, sv.duty_c, 1.0e-6f));

    TEST_CHECK(Svpwm_Generate(1000.0f, 500.0f, 100.0f,
                              0.02f, 0.98f, &sv));
    TEST_CHECK(sv.saturated);
    TEST_CHECK((sv.duty_a >= 0.02f) && (sv.duty_a <= 0.98f));
    TEST_CHECK((sv.duty_b >= 0.02f) && (sv.duty_b <= 0.98f));
    TEST_CHECK((sv.duty_c >= 0.02f) && (sv.duty_c <= 0.98f));

    TEST_CHECK(RectifierPwm_Generate(0.0f, 0.02f, 0.98f, &rect));
    TEST_CHECK(TEST_NEAR(rect.duty_a, 0.5f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(rect.duty_b, 0.5f, 1.0e-6f));
    TEST_CHECK(!rect.saturated);
    TEST_CHECK(RectifierPwm_Generate(0.5f, 0.02f, 0.98f, &rect));
    TEST_CHECK(TEST_NEAR(rect.duty_a, 0.75f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(rect.duty_b, 0.25f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(rect.modulation, 0.5f, 1.0e-6f));
    TEST_CHECK(!rect.saturated);
    TEST_CHECK(TEST_NEAR(rect.duty_a + rect.duty_b, 1.0f, 1.0e-6f));
    TEST_CHECK(RectifierPwm_Generate(1.0f, 0.02f, 0.98f, &rect));
    TEST_CHECK(rect.saturated);
    TEST_CHECK(TEST_NEAR(rect.modulation, 0.96f, 1.0e-6f));
    TEST_CHECK(RectifierPwm_Generate(-1.0f, 0.02f, 0.98f, &rect));
    TEST_CHECK(rect.saturated);
    TEST_CHECK(TEST_NEAR(rect.modulation, -0.96f, 1.0e-6f));
    TEST_CHECK(RectifierPwm_Generate(2.0f, 0.02f, 0.98f, &rect));
    TEST_CHECK(rect.saturated);
    TEST_CHECK(TEST_NEAR(rect.duty_a, 0.98f, 1.0e-6f));
    return true;
}

static InverterControlConfig Test_InverterConfig(void)
{
    InverterControlConfig cfg = {0};
    cfg.sample_time_s = 50.0e-6f;
    cfg.output_frequency_hz = 60.0f;
    cfg.voltage_rms_max = 100.0f;
    cfg.reference_slew_v_per_s = 1.0e6f;
    cfg.feedforward_gain = 0.0f;
    cfg.voltage_qpr_kp = 0.5f;
    cfg.voltage_qpr_kr = 0.0f;
    cfg.voltage_qpr_bandwidth_rad_s = 5.0f;
    cfg.current_reference_limit_a = 20.0f;
    cfg.current_qpr_kp = 2.0f;
    cfg.current_qpr_kr = 0.0f;
    cfg.current_qpr_bandwidth_rad_s = 20.0f;
    cfg.command_limit_v = 40.0f;
    cfg.dc_voltage_min_v = 10.0f;
    cfg.duty_min = 0.02f;
    cfg.duty_max = 0.98f;
    return cfg;
}

static bool Test_InverterCascade(void)
{
    InverterControl control;
    InverterControlConfig cfg = Test_InverterConfig();
    InverterControlOutput out;
    Measurements m = {0};

    m.valid = true;
    m.vdc = 100.0f;
    TEST_CHECK(InverterControl_Init(&control, &cfg));
    InverterControl_SetReference(&control, 10.0f);
    TEST_CHECK(InverterControl_Step(&control, &m, true, &out));
    TEST_CHECK(out.valid && out.pwm.valid);
    TEST_CHECK(out.reference.beta < -10.0f);
    TEST_CHECK(out.current_reference.beta < -1.0f);
    TEST_CHECK(fabsf(out.voltage_command.beta)
               > fabsf(out.current_reference.beta));
    TEST_CHECK(fabsf(out.current_reference.beta)
               <= cfg.current_reference_limit_a);
    TEST_CHECK(InverterControl_SetFrequency(&control, 30.0f));
    TEST_CHECK(TEST_NEAR(control.cfg.output_frequency_hz,
                         30.0f, 1.0e-6f));
    return true;
}

static bool Test_InverterOpenLoop(void)
{
    InverterControl first;
    InverterControl second;
    InverterControlOutput out_first;
    InverterControlOutput out_second;
    InverterControlConfig cfg = Test_InverterConfig();
    Measurements m_first = {0};
    Measurements m_second = {0};
    float saved_qpr_state;
    unsigned int i;

    cfg.reference_slew_v_per_s = 100.0f;
    m_first.valid = true;
    m_first.vdc = 60.0f;
    m_first.ia = 1.0f;
    m_first.ib = -0.5f;
    m_first.vab = 25.0f;
    m_first.vbc = -10.0f;
    m_second = m_first;
    m_second.ia = -3.0f;
    m_second.ib = 2.0f;
    m_second.vab = -40.0f;
    m_second.vbc = 35.0f;

    TEST_CHECK(InverterControl_Init(&first, &cfg));
    TEST_CHECK(InverterControl_Init(&second, &cfg));
    InverterControl_SetReference(&first, 10.0f);
    InverterControl_SetReference(&second, 10.0f);

    first.voltage_alpha_qpr.y1 = 7.0f;
    first.current_beta_qpr.e1 = -4.0f;
    second.voltage_alpha_qpr.y1 = 7.0f;
    second.current_beta_qpr.e1 = -4.0f;
    saved_qpr_state = first.voltage_alpha_qpr.y1;

    TEST_CHECK(InverterControl_StepOpenLoop(
        &first, &m_first, true, &out_first));
    TEST_CHECK(InverterControl_StepOpenLoop(
        &second, &m_second, true, &out_second));
    TEST_CHECK(out_first.valid && out_first.pwm.valid);
    TEST_CHECK(TEST_NEAR(first.reference_rms,
                         cfg.reference_slew_v_per_s
                             * cfg.sample_time_s,
                         1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.voltage_command.alpha,
                         out_first.reference.alpha, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.voltage_command.beta,
                         out_first.reference.beta, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.current_reference.alpha,
                         0.0f, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.current_reference.beta,
                         0.0f, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.pwm.duty_a,
                         out_second.pwm.duty_a, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.pwm.duty_b,
                         out_second.pwm.duty_b, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.pwm.duty_c,
                         out_second.pwm.duty_c, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(first.voltage_alpha_qpr.y1,
                         saved_qpr_state, 1.0e-7f));

    cfg.reference_slew_v_per_s = 1.0e6f;
    for (i = 0U; i < 2U; i++)
    {
        InverterControl sweep;
        InverterControlOutput sweep_out;
        Measurements sweep_m = {0};
        float vdc = (i == 0U) ? 30.0f : 65.0f;
        unsigned int sample;

        sweep_m.valid = true;
        sweep_m.vdc = vdc;
        TEST_CHECK(InverterControl_Init(&sweep, &cfg));
        InverterControl_SetReference(
            &sweep,
            vdc * APP_INVERTER_OUTPUT_LINE_RMS_RATIO
                * APP_INV_SQRT3_F);
        for (sample = 0U; sample < 400U; sample++)
        {
            TEST_CHECK(InverterControl_StepOpenLoop(
                &sweep, &sweep_m, true, &sweep_out));
            TEST_CHECK(!sweep_out.pwm.saturated);
            TEST_CHECK((sweep_out.pwm.duty_a >= cfg.duty_min)
                    && (sweep_out.pwm.duty_a <= cfg.duty_max));
            TEST_CHECK((sweep_out.pwm.duty_b >= cfg.duty_min)
                    && (sweep_out.pwm.duty_b <= cfg.duty_max));
            TEST_CHECK((sweep_out.pwm.duty_c >= cfg.duty_min)
                    && (sweep_out.pwm.duty_c <= cfg.duty_max));
        }
    }

    TEST_CHECK(InverterControl_StepOpenLoop(
        &first, &m_first, false, &out_first));
    TEST_CHECK(TEST_NEAR(first.reference_rms, 0.0f, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.pwm.duty_a, 0.5f, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.pwm.duty_b, 0.5f, 1.0e-7f));
    TEST_CHECK(TEST_NEAR(out_first.pwm.duty_c, 0.5f, 1.0e-7f));
    return true;
}

static RectifierControlConfig Test_RectifierConfig(void)
{
    RectifierControlConfig cfg = {0};
    cfg.sample_time_s = 50.0e-6f;
    cfg.line_frequency_hz = 50.0f;
    cfg.outer_loop_divider = 20U;
    cfg.rms_filter_time_constant_s = 0.02f;
    cfg.input_voltage_rms_min_v = 1.0f;
    cfg.dc_voltage_max_v = 200.0f;
    cfg.dc_reference_slew_v_per_s = 200.0f;
    cfg.dc_ready_tolerance_v = 2.0f;
    cfg.dc_ready_confirm_samples = 5U;
    cfg.current_rms_max_a = 10.0f;
    cfg.dc_pi_kp = 0.1f;
    cfg.dc_pi_ki = 1.0f;
    cfg.dc_pi_kaw = 20.0f;
    cfg.current_qpr_kp = 1.0f;
    cfg.current_qpr_kr = 0.5f;
    cfg.current_qpr_bandwidth_rad_s = 10.0f;
    cfg.inductor_voltage_limit_v = 200.0f;
    cfg.dc_voltage_min_v = 10.0f;
    cfg.current_reference_sign = 1.0f;
    cfg.bridge_polarity = 1.0f;
    cfg.notch_zero_damping = 0.01f;
    cfg.notch_pole_damping = 0.5f;
    cfg.duty_min = 0.02f;
    cfg.duty_max = 0.98f;
    return cfg;
}

static bool Test_RectifierControl(void)
{
    RectifierControl control;
    RectifierControlConfig cfg = Test_RectifierConfig();
    RectifierControlOutput out;
    Measurements m = {0};
    unsigned int i;
    float time;

    m.valid = true;
    m.vdc = 50.0f;
    TEST_CHECK(RectifierControl_Init(&control, &cfg));
    RectifierControl_SetDcReference(&control, 150.0f);

    /* 先在PWM关闭状态建立输入RMS估计。 */
    for (i = 0U; i < 4000U; i++)
    {
        time = cfg.sample_time_s * (float)i;
        m.vin = 100.0f * 1.41421356237f
              * cosf(2.0f * APP_PI_F * 50.0f * time);
        TEST_CHECK(RectifierControl_Step(&control, &m, false, &out));
    }
    TEST_CHECK(TEST_NEAR(control.vin_rms_v, 100.0f, 3.0f));

    for (i = 0U; i < 1000U; i++)
    {
        time = cfg.sample_time_s * (float)(4000U + i);
        m.vin = 100.0f * 1.41421356237f
              * cosf(2.0f * APP_PI_F * 50.0f * time);
        TEST_CHECK(RectifierControl_Step(&control, &m, true, &out));
        TEST_CHECK((out.current_reference * m.vin) >= -1.0e-4f);
    }

    /* 200 V/s软启动从0 V参考起步，50 ms后约为10 V。 */
    TEST_CHECK(TEST_NEAR(out.dc_voltage_reference, 10.0f, 0.2f));
    TEST_CHECK(out.input_voltage_rms > 90.0f);
    TEST_CHECK(out.pwm.valid);
    return true;
}

static ProtectionConfig Test_ProtectionConfig(void)
{
    ProtectionConfig cfg;
    cfg.input_current_abs_max_a = 10.0f;
    cfg.phase_current_abs_max_a = 10.0f;
    cfg.input_voltage_abs_max_v = 300.0f;
    cfg.dc_voltage_min_run_v = 20.0f;
    cfg.dc_voltage_max_v = 200.0f;
    cfg.output_voltage_abs_max_v = 100.0f;
    cfg.stale_limit_samples = 2U;
    return cfg;
}

static bool Test_Protection(void)
{
    Protection protection;
    ProtectionConfig cfg = Test_ProtectionConfig();
    Measurements m = {0};

    m.valid = true;
    m.vdc = 50.0f;
    m.sequence = 1U;
    Protection_Init(&protection);
    TEST_CHECK(Protection_Evaluate(&protection, &cfg, &m,
                                   true, false, false) == 0UL);
    m.iin = 11.0f;
    TEST_CHECK((Protection_Evaluate(&protection, &cfg, &m,
                                    true, false, false)
                & PROTECTION_FAULT_INPUT_OVERCURRENT) != 0UL);
    TEST_CHECK(!Protection_ClearLatched(&protection));
    m.iin = 0.0f;
    m.sequence++;
    TEST_CHECK(Protection_Evaluate(&protection, &cfg, &m,
                                   true, false, false) == 0UL);
    TEST_CHECK(Protection_ClearLatched(&protection));
    TEST_CHECK(protection.latched_faults == 0UL);

    (void)Protection_Evaluate(&protection, &cfg, &m,
                              true, false, false);
    TEST_CHECK((Protection_Evaluate(&protection, &cfg, &m,
                                    true, false, false)
                & PROTECTION_FAULT_SAMPLE_STALE) != 0UL);
    return true;
}

static bool Test_PowerState(void)
{
    PowerStateMachine machine;
    PowerStateConfig cfg = {2U, 2U, 2U};
    PowerStateInput in = {0};

    PowerState_Init(&machine);
    in.board_config_valid = true;
    in.measurement_valid = true;
    in.start_request = true;
    TEST_CHECK(machine.state == OFF);
    PowerState_Step(&machine, &cfg, &in);
    TEST_CHECK(machine.state == SELF_TEST);
    PowerState_Step(&machine, &cfg, &in);
    PowerState_Step(&machine, &cfg, &in);
    TEST_CHECK(machine.state == PRECHARGE);
    in.precharge_done = true;
    PowerState_Step(&machine, &cfg, &in);
    TEST_CHECK(machine.state == READY);
    in.phase_ready = true;
    PowerState_Step(&machine, &cfg, &in);
    PowerState_Step(&machine, &cfg, &in);
    TEST_CHECK(machine.state == RUN);
    TEST_CHECK(machine.pwm_allowed);

    in.active_faults = PROTECTION_FAULT_EXTERNAL;
    PowerState_Step(&machine, &cfg, &in);
    TEST_CHECK(machine.state == FAULT_LATCH);
    TEST_CHECK(!machine.pwm_allowed);
    in.active_faults = 0UL;
    in.start_request = false;
    in.stop_request = true;
    in.reset_fault_request = true;
    PowerState_Step(&machine, &cfg, &in);
    TEST_CHECK(machine.state == DISCHARGE);
    in.discharge_done = true;
    PowerState_Step(&machine, &cfg, &in);
    PowerState_Step(&machine, &cfg, &in);
    TEST_CHECK(machine.state == OFF);
    return true;
}

static control_config_t Test_ValidBoardConfig(void)
{
    control_config_t cfg = g_board_power_config;

    cfg.config_valid = true;
    cfg.adc_calibrated = true;
    cfg.gate_driver_pins_valid = true;
    cfg.power_stage_valid = true;
    cfg.deadtime_valid = true;
    cfg.protection_thresholds_valid = true;
    cfg.measurement.ia.gain = 1.0f;
    cfg.measurement.ib.gain = 1.0f;
    cfg.measurement.vab.gain = 1.0f;
    cfg.measurement.vbc.gain = 1.0f;
    cfg.measurement.vdc.gain = 0.0f;
    cfg.inverter.voltage_qpr_kp = 1.0f;
    cfg.inverter.current_qpr_kp = 1.0f;
    return cfg;
}

static bool Test_InverterOnlyAppFlow(void)
{
    control_config_t cfg = Test_ValidBoardConfig();
    AppControl app;
    AppCommand command = {0};
    AppOutput out;
    AdcRawFrame raw = {0};
    unsigned int i;

    cfg.measurement.ia = Test_Cal(2000.0f, 0.01f);
    cfg.measurement.ib = Test_Cal(2000.0f, 0.01f);
    cfg.measurement.vab = Test_Cal(2000.0f, 0.1f);
    cfg.measurement.vbc = Test_Cal(2000.0f, 0.1f);
    cfg.protection.dc_voltage_min_run_v = 10.0f;
    cfg.state.self_test_confirm_samples = 1U;
    cfg.state.ready_confirm_samples = 1U;
    cfg.state.discharge_confirm_samples = 1U;

    TEST_CHECK(AppControl_Init(&app));
    app.cfg = &cfg;
    TEST_CHECK(app.mode == MODE2_INVERTER);
    TEST_CHECK(app.inverter_run_mode == INVERTER_CLOSED_LOOP);
    TEST_CHECK(!app.rectifier.initialized);
    TEST_CHECK(!AppControl_SetMode(&app, MODE0_FULL));
    TEST_CHECK(!AppControl_SetMode(&app, MODE1_RECTIFIER));
    TEST_CHECK(AppControl_SetMode(&app, MODE2_INVERTER));
    TEST_CHECK(AppControl_SetInverterRunMode(
        &app, INVERTER_OPEN_LOOP));
    TEST_CHECK(app.inverter_run_mode == INVERTER_OPEN_LOOP);
    TEST_CHECK(!AppControl_SetInverterRunMode(
        &app, (inverter_run_mode_t)2));
    TEST_CHECK(AppControl_SetInverterRunMode(
        &app, INVERTER_CLOSED_LOOP));

    raw.ia = 2000U;
    raw.ib = 2000U;
    raw.vab = 2000U;
    raw.vbc = 2000U;
    raw.vdc = UINT16_MAX;
    raw.valid = true;
    command.enable = true;
    command.precharge_done = false;
    command.phase_ready = false;
    /* 比例模式必须忽略独立输出参考，只按 Vdc 推导。 */
    command.inverter_vrms_ref = 1.0f;
    command.dc_voltage_ref = 30.0f;

    for (i = 1U; i <= 4U; i++)
    {
        raw.sequence = i;
        TEST_CHECK(AppControl_Step(&app, &raw, &command, &out));
    }

    TEST_CHECK(out.state == RUN);
    TEST_CHECK(out.pwm_allowed);
    TEST_CHECK(out.inverter.enabled);
    TEST_CHECK(!AppControl_SetInverterRunMode(
        &app, INVERTER_OPEN_LOOP));
    TEST_CHECK(!out.rectifier.enabled);
    TEST_CHECK(TEST_NEAR(out.rectifier.leg_a, 0.5f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(out.measurement.vdc, 0.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(
        app.inverter.reference_target_rms,
        30.0f * APP_INVERTER_OUTPUT_LINE_RMS_RATIO
            * APP_INV_SQRT3_F,
        1.0e-5f));

    command.dc_voltage_ref = 65.0f;
    raw.sequence++;
    TEST_CHECK(AppControl_Step(&app, &raw, &command, &out));
    TEST_CHECK(TEST_NEAR(
        app.inverter.reference_target_rms,
        65.0f * APP_INVERTER_OUTPUT_LINE_RMS_RATIO
            * APP_INV_SQRT3_F,
        1.0e-5f));

    command.dc_voltage_ref = 30.0f;
    raw.vdc = 0U;
    raw.sequence++;
    TEST_CHECK(AppControl_Step(&app, &raw, &command, &out));
    TEST_CHECK(out.pwm_allowed);
    TEST_CHECK(out.state == RUN);
    TEST_CHECK((out.faults & PROTECTION_FAULT_DC_OVERVOLTAGE) == 0U);
    TEST_CHECK((out.faults & PROTECTION_FAULT_DC_UNDERVOLTAGE) == 0U);
    TEST_CHECK((out.faults & PROTECTION_FAULT_DC_MISMATCH) == 0U);
    TEST_CHECK(TEST_NEAR(
        app.inverter.reference_target_rms,
        30.0f * APP_INVERTER_OUTPUT_LINE_RMS_RATIO
            * APP_INV_SQRT3_F,
        1.0e-5f));

    command.enable = false;
    raw.sequence++;
    TEST_CHECK(AppControl_Step(&app, &raw, &command, &out));
    TEST_CHECK(out.state == OFF);
    TEST_CHECK(!out.pwm_allowed);
    TEST_CHECK(!out.inverter.enabled);
    TEST_CHECK(!out.rectifier.enabled);
    TEST_CHECK(AppControl_SetInverterRunMode(
        &app, INVERTER_OPEN_LOOP));

    return true;
}

static bool Test_OpenLoopProtection(void)
{
    control_config_t cfg = Test_ValidBoardConfig();
    AppControl app;
    AppCommand command = {0};
    AppOutput out;
    AdcRawFrame raw = {0};
    unsigned int i;

    cfg.measurement.ia = Test_Cal(2000.0f, 0.01f);
    cfg.measurement.ib = Test_Cal(2000.0f, 0.01f);
    cfg.measurement.vab = Test_Cal(2000.0f, 0.1f);
    cfg.measurement.vbc = Test_Cal(2000.0f, 0.1f);
    cfg.state.self_test_confirm_samples = 1U;
    cfg.state.ready_confirm_samples = 1U;
    cfg.state.discharge_confirm_samples = 1U;

    TEST_CHECK(AppControl_Init(&app));
    app.cfg = &cfg;
    TEST_CHECK(AppControl_SetInverterRunMode(
        &app, INVERTER_OPEN_LOOP));

    raw.ia = 2000U;
    raw.ib = 2000U;
    raw.vab = 2000U;
    raw.vbc = 2000U;
    raw.vdc = UINT16_MAX;
    raw.valid = true;
    command.enable = true;
    command.dc_voltage_ref = 30.0f;

    for (i = 1U; i <= 4U; i++)
    {
        raw.sequence = i;
        TEST_CHECK(AppControl_Step(&app, &raw, &command, &out));
    }
    TEST_CHECK(out.state == RUN);
    TEST_CHECK(out.pwm_allowed);
    TEST_CHECK(out.inverter.enabled);
    TEST_CHECK(app.inverter_run_mode == INVERTER_OPEN_LOOP);

    raw.ia = 2500U;
    raw.sequence++;
    TEST_CHECK(AppControl_Step(&app, &raw, &command, &out));
    TEST_CHECK(out.state == FAULT_LATCH);
    TEST_CHECK(!out.pwm_allowed);
    TEST_CHECK(!out.inverter.enabled);
    TEST_CHECK((out.faults & PROTECTION_FAULT_PHASE_OVERCURRENT) != 0U);
    TEST_CHECK(AppControl_SetInverterRunMode(
        &app, INVERTER_CLOSED_LOOP));
    TEST_CHECK(app.inverter_run_mode == INVERTER_CLOSED_LOOP);
    TEST_CHECK(app.state.state == FAULT_LATCH);
    TEST_CHECK((app.protection.latched_faults
                & PROTECTION_FAULT_PHASE_OVERCURRENT) != 0U);
    return true;
}

static bool Test_BoardConfigGates(void)
{
    control_config_t cfg = Test_ValidBoardConfig();

    TEST_CHECK(BoardPower_ValidateConfig(&cfg));
    cfg.dc_voltage_ref = 29.0f;
    TEST_CHECK(!BoardPower_ValidateConfig(&cfg));
    cfg.dc_voltage_ref = 65.0f;
    cfg.output_line_voltage_rms =
        65.0f * APP_INVERTER_OUTPUT_LINE_RMS_RATIO;
    TEST_CHECK(BoardPower_ValidateConfig(&cfg));
    cfg.dc_voltage_ref = 66.0f;
    cfg.output_line_voltage_rms =
        66.0f * APP_INVERTER_OUTPUT_LINE_RMS_RATIO;
    TEST_CHECK(!BoardPower_ValidateConfig(&cfg));
    cfg.dc_voltage_ref = APP_INVERTER_DC_VOLTAGE_DEFAULT_V;
    cfg.output_line_voltage_rms =
        APP_INVERTER_DC_VOLTAGE_DEFAULT_V
        * APP_INVERTER_OUTPUT_LINE_RMS_RATIO;
    cfg.rectifier.sample_time_s = 0.0f;
    cfg.rectifier.dc_pi_kp = 0.0f;
    cfg.rectifier.current_qpr_kp = 0.0f;
    TEST_CHECK(BoardPower_ValidateConfig(&cfg));
    cfg.measurement.ia.gain = 0.0f;
    TEST_CHECK(!BoardPower_ValidateConfig(&cfg));
    cfg.measurement.ia.gain = 1.0f;
    cfg.adc_calibrated = false;
    TEST_CHECK(!BoardPower_ValidateConfig(&cfg));
    cfg.adc_calibrated = true;
    cfg.gate_driver_pins_valid = false;
    TEST_CHECK(!BoardPower_ValidateConfig(&cfg));
    cfg.gate_driver_pins_valid = true;
    cfg.power_stage_valid = false;
    TEST_CHECK(!BoardPower_ValidateConfig(&cfg));
    cfg.power_stage_valid = true;
    cfg.deadtime_valid = false;
    TEST_CHECK(!BoardPower_ValidateConfig(&cfg));
    cfg.deadtime_valid = true;
    cfg.protection_thresholds_valid = false;
    TEST_CHECK(!BoardPower_ValidateConfig(&cfg));
    cfg.protection_thresholds_valid = true;
    cfg.inverter.current_qpr_kp = 0.0f;
    cfg.inverter.current_qpr_kr = 0.0f;
    TEST_CHECK(!BoardPower_ValidateConfig(&cfg));
    return true;
}

static bool Test_PublicApiAndVdcSetting(void)
{
    const AppStatus *status;
    const AppPwmCommand *pwm;
    uint32_t pair[4];
    unsigned int i;

    App_Init();
    status = App_GetStatus();
    TEST_CHECK(status != NULL);
    TEST_CHECK(BoardPower_ConfigValid());
    TEST_CHECK(status->state == OFF);
    TEST_CHECK(status->board_config_valid);
    TEST_CHECK(status->mode == MODE2_INVERTER);
    TEST_CHECK(status->inverter_run_mode == INVERTER_CLOSED_LOOP);
    TEST_CHECK(TEST_NEAR(status->output_line_voltage_reference_v,
                         32.0f, 1.0e-5f));
    TEST_CHECK(TEST_NEAR(status->dc_voltage_reference_v,
                         60.0f, 1.0e-5f));
    TEST_CHECK(!App_RequestMode(MODE0_FULL));
    TEST_CHECK(!App_RequestMode(MODE1_RECTIFIER));
    TEST_CHECK(App_RequestMode(MODE2_INVERTER));
    TEST_CHECK(App_SetInverterRunMode(INVERTER_OPEN_LOOP));
    TEST_CHECK(App_GetStatus()->inverter_run_mode
               == INVERTER_OPEN_LOOP);
    TEST_CHECK(App_SetInverterRunMode(INVERTER_CLOSED_LOOP));
    TEST_CHECK(!App_SetInverterRunMode((inverter_run_mode_t)2));
    TEST_CHECK(App_SetOutputFrequency(30U));
    TEST_CHECK(App_SetOutputLineVoltageReference(32.0f));
    TEST_CHECK(!App_SetOutputLineVoltageReference(30.0f));
    TEST_CHECK(!App_SetOutputLineVoltageReference(40.0f));
    TEST_CHECK(!App_SetOutputLineVoltageReference(300.0f));
    TEST_CHECK(!App_SetDcVoltageReference(29.0f));
    TEST_CHECK(App_SetDcVoltageReference(65.0f));
    TEST_CHECK(TEST_NEAR(
        App_GetStatus()->output_line_voltage_reference_v,
        65.0f * APP_INVERTER_OUTPUT_LINE_RMS_RATIO, 1.0e-5f));
    TEST_CHECK(!App_SetDcVoltageReference(66.0f));
    TEST_CHECK(App_SetDcVoltageReference(30.0f));
    TEST_CHECK(TEST_NEAR(
        App_GetStatus()->output_line_voltage_reference_v,
        16.0f, 1.0e-5f));
    TEST_CHECK(App_SetOutputLineVoltageReference(16.0f));

    pair[0] = ((uint32_t)2048U << 16) | 2048U;
    pair[1] = ((uint32_t)2085U << 16) | 2085U;
    pair[2] = ((uint32_t)2110U << 16) | 2110U;
    pair[3] = ((uint32_t)2048U << 16) | 1833U;
    TEST_CHECK(App_ApplyAdcPairs(pair, 1U));
    pair[3] = ((uint32_t)3000U << 16) | 1833U;
    TEST_CHECK(App_ApplyAdcPairs(pair, 2U));
    TEST_CHECK(App_SetInverterRunMode(INVERTER_OPEN_LOOP));
    App_RequestStart();
    TEST_CHECK(!App_SetInverterRunMode(INVERTER_CLOSED_LOOP));
    TEST_CHECK(!App_SetDcVoltageReference(31.0f));
    for (i = 3U; i <= 50U; i++)
    {
        TEST_CHECK(App_ApplyAdcPairs(pair, i));
        App_FastStep20kHz();
    }

    status = App_GetStatus();
    pwm = App_GetPwmCommand();
    TEST_CHECK(status->state == RUN);
    TEST_CHECK(status->pwm_allowed);
    TEST_CHECK(status->inverter_run_mode == INVERTER_OPEN_LOOP);
    TEST_CHECK(!App_SetInverterRunMode(INVERTER_CLOSED_LOOP));
    TEST_CHECK(pwm->inverter_enable_request);
    TEST_CHECK(!pwm->rectifier_enable_request);
    TEST_CHECK(TEST_NEAR(pwm->rectifier_a, 0.5f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(status->dc_voltage_v, 0.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(status->dc_voltage_reference_v, 30.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(
        status->output_line_voltage_reference_v,
        30.0f * APP_INVERTER_OUTPUT_LINE_RMS_RATIO,
        1.0e-4f));
    TEST_CHECK(!App_SetDcVoltageReference(60.0f));

    App_RequestStop();
    for (i = 51U; i <= 75U; i++)
    {
        TEST_CHECK(App_ApplyAdcPairs(pair, i));
        App_FastStep20kHz();
    }
    TEST_CHECK(App_GetStatus()->state == OFF);
    TEST_CHECK(App_SetInverterRunMode(INVERTER_CLOSED_LOOP));
    TEST_CHECK(App_SetDcVoltageReference(60.0f));
    TEST_CHECK(TEST_NEAR(
        App_GetStatus()->output_line_voltage_reference_v,
        32.0f, 1.0e-5f));

    App_TripFromISR(PROTECTION_FAULT_EXTERNAL);
    TEST_CHECK(!App_GetPwmCommand()->inverter_enable_request);
    TEST_CHECK(!App_GetPwmCommand()->rectifier_enable_request);
    return true;
}

static bool Test_IsrFaultResetSemantics(void)
{
    const AppStatus *status;
    uint32_t pair[4];

    pair[0] = ((uint32_t)2048U << 16) | 2048U;
    pair[1] = ((uint32_t)2048U << 16) | 2048U;
    pair[2] = ((uint32_t)2048U << 16) | 2048U;
    pair[3] = ((uint32_t)2048U << 16) | 2048U;

    App_Init();
    App_TripFromISR(PROTECTION_FAULT_EXTERNAL
                  | PROTECTION_FAULT_LOOP_OVERRUN);
    TEST_CHECK(App_ApplyAdcPairs(pair, 1U));
    App_FastStep20kHz();
    status = App_GetStatus();
    TEST_CHECK(status->state == FAULT_LATCH);
    TEST_CHECK(!status->pwm_allowed);
    TEST_CHECK((status->faults & PROTECTION_FAULT_EXTERNAL) != 0U);
    TEST_CHECK((status->faults & PROTECTION_FAULT_LOOP_OVERRUN) != 0U);
    TEST_CHECK(App_SetInverterRunMode(INVERTER_OPEN_LOOP));
    TEST_CHECK(App_GetStatus()->inverter_run_mode
               == INVERTER_OPEN_LOOP);
    TEST_CHECK(App_SetDcVoltageReference(59.0f));
    TEST_CHECK(TEST_NEAR(App_GetStatus()->dc_voltage_reference_v,
                         59.0f, 1.0e-6f));
    TEST_CHECK(TEST_NEAR(
        App_GetStatus()->output_line_voltage_reference_v,
        59.0f * APP_INVERTER_OUTPUT_LINE_RMS_RATIO,
        1.0e-5f));

    App_ResetFault();
    TEST_CHECK(App_ApplyAdcPairs(pair, 2U));
    App_FastStep20kHz();
    TEST_CHECK(App_GetStatus()->faults == PROTECTION_FAULT_NONE);
    TEST_CHECK(App_GetStatus()->inverter_run_mode
               == INVERTER_OPEN_LOOP);

    App_TripFromISR(PROTECTION_FAULT_LOOP_OVERRUN);
    TEST_CHECK(App_ApplyAdcPairs(pair, 3U));
    App_FastStep20kHz();
    status = App_GetStatus();
    TEST_CHECK((status->faults & PROTECTION_FAULT_LOOP_OVERRUN) != 0U);
    TEST_CHECK((status->faults & PROTECTION_FAULT_EXTERNAL) == 0U);

    App_ResetFault();
    TEST_CHECK(App_ApplyAdcPairs(pair, 4U));
    App_FastStep20kHz();
    TEST_CHECK(App_GetStatus()->faults == PROTECTION_FAULT_NONE);

    /* 复位后的新故障必须能重新锁存，不能被旧的清零操作覆盖。 */
    App_TripFromISR(PROTECTION_FAULT_MEASUREMENT);
    App_FastStep20kHz();
    TEST_CHECK((App_GetStatus()->faults
                & PROTECTION_FAULT_MEASUREMENT) != 0U);
    return true;
}

typedef bool (*TestFunction)(void);

typedef struct
{
    const char *name;
    TestFunction run;
} TestCase;

int main(void)
{
    static const TestCase tests[] =
    {
        {"measurement", Test_Measurement},
        {"dual ADC rank mapping", Test_AdcRankMapping},
        {"inverter-only ADC path", Test_InverterMeasurementPath},
        {"phase recurrence", Test_PhaseRecurrence},
        {"PI anti-windup", Test_PiAntiWindup},
        {"Tustin QPR", Test_Qpr},
        {"Tustin notch", Test_Notch},
        {"SVPWM and rectifier PWM", Test_Modulation},
        {"inverter cascaded loops", Test_InverterCascade},
        {"inverter open loop", Test_InverterOpenLoop},
        {"rectifier synchronized loop", Test_RectifierControl},
        {"protection latch", Test_Protection},
        {"power state machine", Test_PowerState},
        {"board configuration gates", Test_BoardConfigGates},
        {"inverter-only app flow", Test_InverterOnlyAppFlow},
        {"open-loop protection", Test_OpenLoopProtection},
        {"public API and Vdc setting", Test_PublicApiAndVdcSetting},
        {"ISR fault reset semantics", Test_IsrFaultResetSemantics}
    };
    size_t i;

    for (i = 0U; i < sizeof(tests) / sizeof(tests[0]); i++)
    {
        bool passed = tests[i].run();
        printf("[%s] %s\n", passed ? "PASS" : "FAIL", tests[i].name);
        if (!passed)
        {
            g_failed++;
        }
    }

    if (g_failed != 0)
    {
        printf("%d test group(s) failed.\n", g_failed);
        return 1;
    }
    printf("All host tests passed.\n");
    return 0;
}
