#include "app_control.h"

#include <math.h>
#include <stddef.h>

#if defined(STM32F407xx)
#include "stm32f4xx.h"
#endif

#define APP_INV_SQRT6_F (0.40824829046386301637f)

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

/* 保护 ISR 与主循环共享的故障位及使能命令，临界区必须短且可恢复原中断状态。 */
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
    return mode == MODE2_INVERTER;
}

static bool AppControl_InverterRunModeValid(inverter_run_mode_t mode)
{
    return (mode == INVERTER_CLOSED_LOOP)
        || (mode == INVERTER_OPEN_LOOP);
}

static bool AppControl_DcReferenceValid(float dc_voltage_v)
{
    return isfinite(dc_voltage_v)
        && (dc_voltage_v >= APP_INVERTER_DC_VOLTAGE_MIN_V)
        && (dc_voltage_v <= APP_INVERTER_DC_VOLTAGE_MAX_V);
}

static bool AppControl_DeratingDcValid(float dc_voltage_v)
{
    return isfinite(dc_voltage_v)
        && (dc_voltage_v
            >= (APP_INVERTER_DC_VOLTAGE_MIN_V
                - APP_INVERTER_DC_MATCH_TOLERANCE_V));
}

static float AppControl_LineReferenceFromDc(float dc_voltage_v)
{
    return dc_voltage_v * APP_INVERTER_OUTPUT_LINE_RMS_RATIO;
}

static float AppControl_PhaseReferenceFromDc(float dc_voltage_v)
{
    return AppControl_LineReferenceFromDc(dc_voltage_v)
         * APP_INV_SQRT3_F;
}

static float AppControl_LimitPhaseReference(
    const InverterControlConfig *cfg,
    float requested_phase_rms,
    float dc_voltage_v)
{
    float max_phase_rms;

    if ((cfg == NULL) || !isfinite(requested_phase_rms)
        || (requested_phase_rms <= 0.0f)
        || !AppControl_DeratingDcValid(dc_voltage_v))
    {
        return 0.0f;
    }

    /*
     * SVPWM允许的最大线电压峰值为(duty_max-duty_min)*Vdc，
     * 因而相电压RMS上限为该值/sqrt(6)。
     */
    max_phase_rms = (cfg->duty_max - cfg->duty_min)
                  * dc_voltage_v * APP_INV_SQRT6_F
                  * APP_INVERTER_VOLTAGE_MARGIN;
    return (requested_phase_rms < max_phase_rms)
        ? requested_phase_rms : max_phase_rms;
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
    app->mode = MODE2_INVERTER;
    app->inverter_run_mode = INVERTER_CLOSED_LOOP;
    Protection_Init(&app->protection);
    PowerState_Init(&app->state);
    if (!InverterControl_Init(&app->inverter, &cfg->inverter))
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

bool AppControl_SetInverterRunMode(AppControl *app,
                                   inverter_run_mode_t mode)
{
    bool state_allows_change;

    if ((app == NULL) || !app->initialized
        || !AppControl_InverterRunModeValid(mode))
    {
        return false;
    }

    state_allows_change =
        ((app->state.state == OFF)
         || (app->state.state == FAULT_LATCH))
        && !app->state.pwm_allowed;
    if (!state_allows_change)
    {
        return false;
    }

    app->inverter_run_mode = mode;
    InverterControl_Reset(&app->inverter);
    return true;
}

bool AppControl_Step(AppControl *app,
                     const AdcRawFrame *raw,
                     const AppCommand *command,
                     AppOutput *out)
{
    Measurements measurement = {0};
    Measurements inverter_measurement = {0};
    PowerStateInput state_input = {0};
    InverterControlOutput inverter = {0};
    bool board_valid;
    bool measurement_valid;
    bool dc_reference_valid;
    bool run;
    bool inverter_enable;
    bool inverter_ok;
    float effective_reference_rms;

    if ((app == NULL) || (raw == NULL) || (command == NULL)
        || (out == NULL) || !app->initialized)
    {
        return false;
    }

    *out = (AppOutput){0};
    AppControl_SetSafeCommands(out);
    board_valid = BoardPower_ValidateConfig(app->cfg);
    measurement_valid =
        Measurement_ConvertInverter(&app->cfg->measurement,
                                    raw, &measurement);
    measurement.valid = measurement_valid;
    dc_reference_valid =
        AppControl_DcReferenceValid(command->dc_voltage_ref);
    inverter_measurement = measurement;
    /*
     * Inverter-only test hardware leaves the Vdc ADC input unconnected.
     * The validated user SET value is therefore the sole DC-link value
     * used for modulation and output-reference derating.
     */
    inverter_measurement.vdc = dc_reference_valid
        ? command->dc_voltage_ref : 0.0f;

    if (board_valid)
    {
        /*
         * Vdc protection is deliberately disabled in this inverter-only
         * fixture because the physical Vdc ADC channel is not connected.
         */
        (void)Protection_Evaluate(&app->protection,
                                  &app->cfg->protection,
                                  &measurement,
                                  false,
                                  command->external_fault,
                                  command->loop_overrun);
        if (command->enable && !dc_reference_valid)
        {
            Protection_ForceFault(&app->protection,
                                  PROTECTION_FAULT_CONTROL);
        }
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
    state_input.precharge_done = true;
    state_input.phase_ready = true;
    state_input.measurement_valid = measurement_valid;
    state_input.discharge_done = true;
    state_input.board_config_valid = board_valid;
    state_input.active_faults = app->protection.active_faults;
    state_input.latched_faults = app->protection.latched_faults;
    PowerState_Step(&app->state, &app->cfg->state, &state_input);

    effective_reference_rms =
        AppControl_LimitPhaseReference(&app->inverter.cfg,
                                       AppControl_PhaseReferenceFromDc(
                                           command->dc_voltage_ref),
                                       command->dc_voltage_ref);
    InverterControl_SetReference(&app->inverter,
                                 effective_reference_rms);
    run = app->state.pwm_allowed;
    inverter_enable = run;
    if (app->inverter_run_mode == INVERTER_CLOSED_LOOP)
    {
        inverter_ok = InverterControl_Step(&app->inverter,
                                           &inverter_measurement,
                                           inverter_enable,
                                           &inverter);
    }
    else if (app->inverter_run_mode == INVERTER_OPEN_LOOP)
    {
        inverter_ok = InverterControl_StepOpenLoop(&app->inverter,
                                                   &inverter_measurement,
                                                   inverter_enable,
                                                   &inverter);
    }
    else
    {
        inverter_ok = false;
    }

    if (inverter_enable && !inverter_ok)
    {
        Protection_ForceFault(&app->protection,
                              PROTECTION_FAULT_CONTROL);
        state_input.active_faults = app->protection.active_faults;
        state_input.latched_faults = app->protection.latched_faults;
        PowerState_Step(&app->state, &app->cfg->state, &state_input);
        inverter_enable = false;
        InverterControl_Reset(&app->inverter);
    }

    out->measurement = measurement;
    out->state = app->state.state;
    out->faults = app->protection.latched_faults;
    out->board_config_valid = board_valid;
    out->pwm_allowed = app->state.pwm_allowed
                    && inverter_enable && inverter_ok;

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
    /* 快环结束后集中发布命令和状态，使板级层读取同一控制周期的结果。 */
    g_app.pwm.inverter_a = g_app.output.inverter.a;
    g_app.pwm.inverter_b = g_app.output.inverter.b;
    g_app.pwm.inverter_c = g_app.output.inverter.c;
    g_app.pwm.rectifier_a = 0.5f;
    g_app.pwm.rectifier_b = 0.5f;
    g_app.pwm.inverter_enable_request =
        g_app.output.pwm_allowed && g_app.output.inverter.enabled;
    g_app.pwm.rectifier_enable_request = false;

    g_app.status.mode = g_app.control.mode;
    g_app.status.inverter_run_mode =
        g_app.control.inverter_run_mode;
    g_app.status.state = g_app.output.state;
    g_app.status.output_frequency_hz =
        g_app.control.inverter.cfg.output_frequency_hz;
    g_app.status.dc_voltage_v = g_app.output.measurement.vdc;
    g_app.status.output_line_voltage_reference_v =
        g_app.control.inverter.reference_target_rms * APP_SQRT3_F;
    g_app.status.dc_voltage_reference_v =
        g_app.command.dc_voltage_ref;
    g_app.status.ia_a = g_app.output.measurement.ia;
    g_app.status.ib_a = g_app.output.measurement.ib;
    g_app.status.vab_v = g_app.output.measurement.vab;
    g_app.status.vbc_v = g_app.output.measurement.vbc;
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
        g_app.command.dc_voltage_ref =
            g_app.control.cfg->dc_voltage_ref;
        g_app.command.inverter_vrms_ref =
            AppControl_PhaseReferenceFromDc(
                g_app.command.dc_voltage_ref);
        InverterControl_SetReference(
            &g_app.control.inverter,
            AppControl_LimitPhaseReference(
                &g_app.control.inverter.cfg,
                g_app.command.inverter_vrms_ref,
                g_app.command.dc_voltage_ref));
        g_app.output.board_config_valid = BoardPower_ConfigValid();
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

bool App_SetInverterRunMode(inverter_run_mode_t mode)
{
    uint32_t primask;
    bool changed = false;
    bool state_allows_change;

    if (!g_app.initialized
        || !AppControl_InverterRunModeValid(mode))
    {
        return false;
    }

    primask = AppRuntime_EnterCritical();
    state_allows_change =
        ((g_app.status.state == OFF)
         || (g_app.status.state == FAULT_LATCH))
        && !g_app.status.pwm_allowed
        && !g_app.command.enable;
    if (state_allows_change)
    {
        changed = AppControl_SetInverterRunMode(&g_app.control, mode);
        if (changed)
        {
            g_app.status.inverter_run_mode = mode;
        }
    }
    AppRuntime_ExitCritical(primask);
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

    if (!Measurement_UnpackInverterAdcPairs(adc_cdr_pairs,
                                            sequence,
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

    /* 先处理异步硬件故障，再消费 ADC 帧，保证故障优先于本拍控制计算。 */
    isr_faults = g_app.isr_faults;
    if (isr_faults != 0UL)
    {
        Protection_ForceFault(&g_app.control.protection, isr_faults);
        g_app.command.external_fault =
            (isr_faults & PROTECTION_FAULT_EXTERNAL) != 0UL;
        g_app.command.loop_overrun =
            (isr_faults & PROTECTION_FAULT_LOOP_OVERRUN) != 0UL;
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
    float derived_line_rms;

    if (!g_app.initialized || !isfinite(line_rms))
    {
        return false;
    }

    /*
     * 比例跟随模式不允许独立改写输出电压；保留API仅用于兼容，
     * 传入值与当前Vdc推导值一致时才报告成功。
     */
    derived_line_rms =
        AppControl_LineReferenceFromDc(g_app.command.dc_voltage_ref);
    return fabsf(line_rms - derived_line_rms) < 1.0e-4f;
}

bool App_SetDcVoltageReference(float volts)
{
    float phase_rms;
    bool state_allows_update =
        ((g_app.status.state == OFF) && !g_app.command.enable)
        || ((g_app.status.state == FAULT_LATCH)
            && !g_app.status.pwm_allowed);

    if (!g_app.initialized || !state_allows_update
        || !AppControl_DcReferenceValid(volts))
    {
        return false;
    }

    phase_rms = AppControl_PhaseReferenceFromDc(volts);
    if (phase_rms > g_app.control.inverter.cfg.voltage_rms_max)
    {
        return false;
    }

    g_app.command.dc_voltage_ref = volts;
    g_app.command.inverter_vrms_ref = phase_rms;
    g_app.status.dc_voltage_reference_v = volts;
    g_app.status.output_line_voltage_reference_v =
        AppControl_LineReferenceFromDc(volts);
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
