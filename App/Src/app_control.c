#include "app_control.h"

#include <math.h>
#include <stddef.h>

#if defined(STM32F407xx)
#include "stm32f4xx.h"
#endif

typedef struct
{
    AppControl control;
    AdcRawFrame raw;
    AppCommand command;
    AppOutput output;
    AppPwmCommand pwm;
    AppStatus status;
    volatile uint32_t isr_faults;
    bool frame_pending;
    bool initialized;
} AppRuntime;

static AppRuntime g_app;

static uint32_t AppRuntime_EnterCritical(void)
{
#if defined(STM32F407xx)
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    __DMB();
    return primask;
#else
    return 0U;
#endif
}

static void AppRuntime_ExitCritical(uint32_t primask)
{
#if defined(STM32F407xx)
    __DMB();
    if ((primask & 1U) == 0U)
    {
        __enable_irq();
    }
#else
    (void)primask;
#endif
}

static bool AppControl_ModeValid(app_mode_t mode)
{
    return (mode == MODE0_FULL)
        || (mode == MODE1_RECTIFIER)
        || (mode == MODE2_INVERTER);
}

static void AppControl_SetSafeCommands(AppOutput *out)
{
    out->inverter.a = 0.5f;
    out->inverter.b = 0.5f;
    out->inverter.c = 0.5f;
    out->inverter.enabled = false;
    out->rectifier.leg_a = 0.5f;
    out->rectifier.leg_b = 0.5f;
    out->rectifier.enabled = false;
    out->pwm_allowed = false;
}

bool AppControl_Init(AppControl *app)
{
    const BoardPowerConfig *cfg;

    if (app == NULL)
    {
        return false;
    }

    *app = (AppControl){0};
    cfg = BoardPower_GetConfig();
    if (cfg == NULL)
    {
        return false;
    }

    app->cfg = cfg;
    app->mode = MODE0_FULL;
    Protection_Init(&app->protection);
    PowerState_Init(&app->state);
    if (!InverterControl_Init(&app->inverter, &cfg->inverter)
        || !RectifierControl_Init(&app->rectifier, &cfg->rectifier))
    {
        return false;
    }

    app->initialized = true;
    return true;
}

void AppControl_Reset(AppControl *app)
{
    if ((app != NULL) && app->initialized)
    {
        InverterControl_Reset(&app->inverter);
        RectifierControl_Reset(&app->rectifier);
        Protection_Init(&app->protection);
        PowerState_Init(&app->state);
        app->mode0_dc_ready_count = 0U;
        app->mode0_inverter_ready = false;
    }
}

bool AppControl_SetMode(AppControl *app, app_mode_t mode)
{
    if ((app == NULL) || !app->initialized
        || (app->state.state != OFF)
        || !AppControl_ModeValid(mode))
    {
        return false;
    }

    app->mode = mode;
    app->mode0_dc_ready_count = 0U;
    app->mode0_inverter_ready = false;
    return true;
}

static bool AppControl_Mode0BusReady(AppControl *app,
                                     const Measurements *measurement,
                                     bool run)
{
    float error;

    if (!run || (app->mode != MODE0_FULL)
        || (measurement == NULL) || !measurement->valid)
    {
        app->mode0_dc_ready_count = 0U;
        app->mode0_inverter_ready = false;
        return false;
    }

    error = fabsf(measurement->vdc
                - app->rectifier.dc_reference_target_v);
    if ((app->rectifier.dc_reference_v
         < app->rectifier.dc_reference_target_v
           - app->cfg->rectifier.dc_ready_tolerance_v)
        || (error > app->cfg->rectifier.dc_ready_tolerance_v))
    {
        app->mode0_dc_ready_count = 0U;
        app->mode0_inverter_ready = false;
        return false;
    }

    if (app->mode0_dc_ready_count
        < app->cfg->rectifier.dc_ready_confirm_samples)
    {
        app->mode0_dc_ready_count++;
    }
    app->mode0_inverter_ready =
        app->mode0_dc_ready_count
        >= app->cfg->rectifier.dc_ready_confirm_samples;
    return app->mode0_inverter_ready;
}

bool AppControl_Step(AppControl *app,
                     const AdcRawFrame *raw,
                     const AppCommand *command,
                     AppOutput *out)
{
    Measurements measurement = {0};
    PowerStateInput state_input = {0};
    InverterControlOutput inverter = {0};
    RectifierControlOutput rectifier = {0};
    bool board_valid;
    bool measurement_valid;
    bool run;
    bool inverter_enable;
    bool rectifier_enable;
    bool inverter_ok;
    bool rectifier_ok;

    if ((app == NULL) || (raw == NULL) || (command == NULL)
        || (out == NULL) || !app->initialized)
    {
        return false;
    }

    *out = (AppOutput){0};
    AppControl_SetSafeCommands(out);
    board_valid = BoardPower_ConfigValid();
    measurement_valid =
        Measurement_Convert(&app->cfg->measurement, raw, &measurement);
    measurement.valid = measurement_valid;

    if (board_valid)
    {
        (void)Protection_Evaluate(&app->protection,
                                  &app->cfg->protection,
                                  &measurement,
                                  app->state.state == RUN,
                                  command->external_fault,
                                  command->loop_overrun);
    }
    else
    {
        app->protection.active_faults = PROTECTION_FAULT_NONE;
        if (command->external_fault)
        {
            Protection_ForceFault(&app->protection,
                                  PROTECTION_FAULT_EXTERNAL);
        }
        if (command->loop_overrun)
        {
            Protection_ForceFault(&app->protection,
                                  PROTECTION_FAULT_LOOP_OVERRUN);
        }
    }

    if (command->reset_fault
        && (app->protection.active_faults == PROTECTION_FAULT_NONE))
    {
        (void)Protection_ClearLatched(&app->protection);
    }

    state_input.start_request = command->enable;
    state_input.stop_request = !command->enable;
    state_input.reset_fault_request = command->reset_fault;
    state_input.precharge_done = command->precharge_done;
    state_input.phase_ready = command->phase_ready;
    state_input.measurement_valid = measurement_valid;
    state_input.discharge_done = measurement_valid
        && (fabsf(measurement.vdc)
            <= app->cfg->protection.dc_voltage_min_run_v);
    state_input.board_config_valid = board_valid;
    state_input.active_faults = app->protection.active_faults;
    state_input.latched_faults = app->protection.latched_faults;
    PowerState_Step(&app->state, &app->cfg->state, &state_input);

    InverterControl_SetReference(&app->inverter,
                                 command->inverter_vrms_ref);
    RectifierControl_SetDcReference(&app->rectifier,
                                    command->dc_voltage_ref);
    run = app->state.pwm_allowed;
    rectifier_enable = run && (app->mode != MODE2_INVERTER);
    inverter_enable = run && (app->mode == MODE2_INVERTER);
    if (app->mode == MODE0_FULL)
    {
        inverter_enable =
            AppControl_Mode0BusReady(app, &measurement, run);
    }
    else
    {
        app->mode0_dc_ready_count = 0U;
        app->mode0_inverter_ready = false;
    }

    rectifier_ok = RectifierControl_Step(&app->rectifier,
                                         &measurement,
                                         rectifier_enable,
                                         &rectifier);
    inverter_ok = InverterControl_Step(&app->inverter,
                                       &measurement,
                                       inverter_enable,
                                       &inverter);

    if ((rectifier_enable && !rectifier_ok)
        || (inverter_enable && !inverter_ok))
    {
        Protection_ForceFault(&app->protection,
                              PROTECTION_FAULT_CONTROL);
        state_input.active_faults = app->protection.active_faults;
        state_input.latched_faults = app->protection.latched_faults;
        PowerState_Step(&app->state, &app->cfg->state, &state_input);
        rectifier_enable = false;
        inverter_enable = false;
        RectifierControl_Reset(&app->rectifier);
        InverterControl_Reset(&app->inverter);
    }

    out->measurement = measurement;
    out->state = app->state.state;
    out->faults = app->protection.latched_faults;
    out->board_config_valid = board_valid;
    out->pwm_allowed = app->state.pwm_allowed
                    && ((rectifier_enable && rectifier_ok)
                     || (inverter_enable && inverter_ok));

    if (rectifier_enable && rectifier_ok && rectifier.pwm.valid)
    {
        out->rectifier.leg_a = rectifier.pwm.duty_a;
        out->rectifier.leg_b = rectifier.pwm.duty_b;
        out->rectifier.enabled = true;
    }
    if (inverter_enable && inverter_ok && inverter.pwm.valid)
    {
        out->inverter.a = inverter.pwm.duty_a;
        out->inverter.b = inverter.pwm.duty_b;
        out->inverter.c = inverter.pwm.duty_c;
        out->inverter.enabled = true;
    }

    if (!out->pwm_allowed)
    {
        AppControl_SetSafeCommands(out);
    }

    return true;
}

static void AppRuntime_UpdatePublic(void)
{
    g_app.pwm.inverter_a = g_app.output.inverter.a;
    g_app.pwm.inverter_b = g_app.output.inverter.b;
    g_app.pwm.inverter_c = g_app.output.inverter.c;
    g_app.pwm.rectifier_a = g_app.output.rectifier.leg_a;
    g_app.pwm.rectifier_b = g_app.output.rectifier.leg_b;
    g_app.pwm.inverter_enable_request =
        g_app.output.pwm_allowed && g_app.output.inverter.enabled;
    g_app.pwm.rectifier_enable_request =
        g_app.output.pwm_allowed && g_app.output.rectifier.enabled;

    g_app.status.mode = g_app.control.mode;
    g_app.status.state = g_app.output.state;
    g_app.status.output_frequency_hz =
        g_app.control.inverter.cfg.output_frequency_hz;
    g_app.status.dc_voltage_v = g_app.output.measurement.vdc;
    g_app.status.output_line_voltage_reference_v =
        g_app.command.inverter_vrms_ref * APP_SQRT3_F;
    g_app.status.dc_voltage_reference_v =
        g_app.command.dc_voltage_ref;
    g_app.status.faults = g_app.output.faults;
    g_app.status.sample_sequence = g_app.output.measurement.sequence;
    g_app.status.board_config_valid =
        g_app.output.board_config_valid;
    g_app.status.pwm_allowed = g_app.output.pwm_allowed;
}

void App_Init(void)
{
    g_app = (AppRuntime){0};
    g_app.initialized = AppControl_Init(&g_app.control);
    if (g_app.initialized)
    {
        g_app.command.inverter_vrms_ref =
            g_app.control.cfg->output_line_voltage_rms * APP_INV_SQRT3_F;
        g_app.command.dc_voltage_ref =
            g_app.control.cfg->dc_voltage_ref;
    }
    g_app.output.state = OFF;
    AppControl_SetSafeCommands(&g_app.output);
    AppRuntime_UpdatePublic();
}

bool App_RequestMode(app_mode_t mode)
{
    bool changed;

    if (!g_app.initialized || (g_app.status.state != OFF))
    {
        return false;
    }
    changed = AppControl_SetMode(&g_app.control, mode);
    if (changed)
    {
        g_app.status.mode = mode;
    }
    return changed;
}

void App_RequestStart(void)
{
    if (g_app.initialized)
    {
        g_app.command.enable = true;
        g_app.command.reset_fault = false;
    }
}

void App_RequestStop(void)
{
    g_app.command.enable = false;
}

bool App_ApplyAdcPairs(const uint32_t adc_cdr_pairs[4],
                       uint32_t sequence)
{
    if ((adc_cdr_pairs == NULL) || !g_app.initialized)
    {
        return false;
    }

    if (!Measurement_UnpackDualAdcPairs(
            adc_cdr_pairs,
            sequence,
            g_app.control.cfg->vin_diagnostic_tolerance_counts,
            &g_app.raw))
    {
        App_TripFromISR(PROTECTION_FAULT_MEASUREMENT);
        return false;
    }

    g_app.frame_pending = true;
    return true;
}

bool App_ApplyAdcSamples(const uint16_t adc_samples[8],
                         uint32_t sequence)
{
    uint32_t pairs[4];
    uint8_t i;

    if ((adc_samples == NULL) || !g_app.initialized)
    {
        return false;
    }

    for (i = 0U; i < 4U; i++)
    {
        pairs[i] = (uint32_t)adc_samples[2U * i]
                 | ((uint32_t)adc_samples[2U * i + 1U] << 16);
    }
    return App_ApplyAdcPairs(pairs, sequence);
}

void App_FastStep20kHz(void)
{
    uint32_t isr_faults;

    if (!g_app.initialized)
    {
        return;
    }

    isr_faults = g_app.isr_faults;
    if (isr_faults != 0UL)
    {
        Protection_ForceFault(&g_app.control.protection, isr_faults);
        g_app.command.external_fault = true;
        g_app.command.enable = false;
    }
    if (!g_app.frame_pending)
    {
        g_app.raw.valid = false;
    }

    (void)AppControl_Step(&g_app.control,
                          &g_app.raw,
                          &g_app.command,
                          &g_app.output);
    g_app.frame_pending = false;
    g_app.command.reset_fault = false;
    AppRuntime_UpdatePublic();
}

void App_BackgroundTask(void)
{
    /* 预留给低速命令解析/遥测；禁止在此直接打开PWM。 */
}

void App_TripFromISR(fault_flags_t faults)
{
    uint32_t primask;

    if (faults == 0UL)
    {
        faults = PROTECTION_FAULT_EXTERNAL;
    }

    /*
     * 故障位可能由不同优先级中断同时置位；短临界区避免读改写丢位，
     * 同时保证复位操作不能覆盖刚到达的硬件故障。
     */
    primask = AppRuntime_EnterCritical();
    g_app.isr_faults |= faults;
    g_app.command.enable = false;
    g_app.pwm.inverter_enable_request = false;
    g_app.pwm.rectifier_enable_request = false;
    g_app.status.pwm_allowed = false;
    AppRuntime_ExitCritical(primask);
}

const AppPwmCommand *App_GetPwmCommand(void)
{
    return &g_app.pwm;
}

const AppStatus *App_GetStatus(void)
{
    return &g_app.status;
}

bool App_SetOutputFrequency(uint16_t frequency_hz)
{
    if (!g_app.initialized || (g_app.status.state != OFF)
        || ((frequency_hz != 30U) && (frequency_hz != 60U)))
    {
        return false;
    }

    if (!InverterControl_SetFrequency(&g_app.control.inverter,
                                      (float)frequency_hz))
    {
        return false;
    }
    g_app.status.output_frequency_hz = (float)frequency_hz;
    return true;
}

bool App_SetOutputLineVoltageReference(float line_rms)
{
    float phase_rms;

    if (!g_app.initialized || !isfinite(line_rms) || (line_rms < 0.0f))
    {
        return false;
    }

    phase_rms = line_rms * APP_INV_SQRT3_F;
    if (phase_rms > g_app.control.inverter.cfg.voltage_rms_max)
    {
        return false;
    }

    g_app.command.inverter_vrms_ref = phase_rms;
    g_app.status.output_line_voltage_reference_v = line_rms;
    return true;
}

bool App_SetDcVoltageReference(float volts)
{
    if (!g_app.initialized || !isfinite(volts) || (volts < 0.0f)
        || (volts > g_app.control.rectifier.cfg.dc_voltage_max_v))
    {
        return false;
    }

    g_app.command.dc_voltage_ref = volts;
    g_app.status.dc_voltage_reference_v = volts;
    return true;
}

void App_ResetFault(void)
{
    uint32_t primask = AppRuntime_EnterCritical();

    g_app.command.enable = false;
    g_app.command.external_fault = false;
    g_app.command.loop_overrun = false;
    g_app.command.reset_fault = true;
    g_app.isr_faults = 0UL;
    AppRuntime_ExitCritical(primask);
}

void App_SetPrechargeDone(bool done)
{
    g_app.command.precharge_done = done;
}

void App_SetPhaseReady(bool ready)
{
    g_app.command.phase_ready = ready;
}
