#include "app_config.h"

#include <math.h>

#if defined(__GNUC__)
#define APP_WEAK __attribute__((weak))
#else
#define APP_WEAK
#endif

#define CH_UNCALIBRATED \
    { .offset_count = 2048.0f, .gain = 0.0f, .raw_min = 0U, .raw_max = 4095U }

/*
 * 安全默认值：物理增益尚未标定且config_valid=false。
 * 必须在实机完成传感器极性、增益、保护阈值和功率级验证后再显式置true。
 */
const BoardPowerConfig g_board_power_config =
{
    .config_valid = false,
    .adc_calibrated = false,
    .gate_driver_pins_valid = false,
    .power_stage_valid = false,
    .deadtime_valid = false,
    .protection_thresholds_valid = false,
    .output_line_voltage_rms = 32.0f,
    .dc_voltage_ref = 60.0f,
    .vin_diagnostic_tolerance_counts = 9U,
    .measurement =
    {
        .iin = CH_UNCALIBRATED,
        .vin = CH_UNCALIBRATED,
        .ia = CH_UNCALIBRATED,
        .ib = CH_UNCALIBRATED,
        .vab = CH_UNCALIBRATED,
        .vbc = CH_UNCALIBRATED,
        .vdc = CH_UNCALIBRATED
    },
    .inverter =
    {
        .sample_time_s = 50.0e-6f,
        .output_frequency_hz = 60.0f,
        .voltage_rms_max = 120.0f,
        .reference_slew_v_per_s = 18.4752f,
        .feedforward_gain = 0.0f,
        .voltage_qpr_kp = 0.0f,
        .voltage_qpr_kr = 0.0f,
        .voltage_qpr_bandwidth_rad_s = 5.0f,
        .current_reference_limit_a = 20.0f,
        .current_qpr_kp = 0.0f,
        .current_qpr_kr = 0.0f,
        .current_qpr_bandwidth_rad_s = 20.0f,
        .command_limit_v = 200.0f,
        .dc_voltage_min_v = 10.0f,
        .duty_min = 0.02f,
        .duty_max = 0.98f
    },
    .rectifier =
    {
        .sample_time_s = 50.0e-6f,
        .line_frequency_hz = 50.0f,
        .outer_loop_divider = 20U,
        .rms_filter_time_constant_s = 0.05f,
        .input_voltage_rms_min_v = 10.0f,
        .dc_voltage_max_v = 450.0f,
        .dc_reference_slew_v_per_s = 60.0f,
        .dc_ready_tolerance_v = 5.0f,
        .dc_ready_confirm_samples = 200U,
        .current_rms_max_a = 20.0f,
        .dc_pi_kp = 0.0f,
        .dc_pi_ki = 0.0f,
        .dc_pi_kaw = 0.0f,
        .current_qpr_kp = 0.0f,
        .current_qpr_kr = 0.0f,
        .current_qpr_bandwidth_rad_s = 5.0f,
        .inductor_voltage_limit_v = 400.0f,
        .dc_voltage_min_v = 10.0f,
        .current_reference_sign = 1.0f,
        .bridge_polarity = 1.0f,
        .notch_zero_damping = 0.02f,
        .notch_pole_damping = 0.5f,
        .duty_min = 0.02f,
        .duty_max = 0.98f
    },
    .protection =
    {
        .input_current_abs_max_a = 25.0f,
        .phase_current_abs_max_a = 25.0f,
        .input_voltage_abs_max_v = 400.0f,
        .dc_voltage_min_run_v = 10.0f,
        .dc_voltage_max_v = 450.0f,
        .output_voltage_abs_max_v = 250.0f,
        .stale_limit_samples = 2U
    },
    .state =
    {
        .self_test_confirm_samples = 4U,
        .ready_confirm_samples = 20U,
        .discharge_confirm_samples = 20U
    }
};

APP_WEAK const BoardPowerConfig *BoardPower_GetConfig(void)
{
    return &g_board_power_config;
}

bool BoardPower_ValidateConfig(const control_config_t *cfg)
{
    if ((cfg == NULL)
        || !cfg->config_valid
        || !cfg->adc_calibrated
        || !cfg->gate_driver_pins_valid
        || !cfg->power_stage_valid
        || !cfg->deadtime_valid
        || !cfg->protection_thresholds_valid)
    {
        return false;
    }

    /*
     * 即使误把config_valid改成true，未标定的零增益仍会继续硬锁RUN。
     * 其余算法参数由各模块Init再次校验。
     */
    return Measurement_CalibrationValid(&cfg->measurement)
        && (cfg->vin_diagnostic_tolerance_counts > 0U)
        && isfinite(cfg->output_line_voltage_rms)
        && isfinite(cfg->dc_voltage_ref)
        && (cfg->output_line_voltage_rms >= 0.0f)
        && (cfg->output_line_voltage_rms
            <= cfg->inverter.voltage_rms_max * APP_SQRT3_F)
        && (cfg->dc_voltage_ref >= 0.0f)
        && (cfg->dc_voltage_ref <= cfg->rectifier.dc_voltage_max_v)
        && isfinite(cfg->inverter.sample_time_s)
        && isfinite(cfg->inverter.output_frequency_hz)
        && isfinite(cfg->inverter.voltage_rms_max)
        && isfinite(cfg->inverter.reference_slew_v_per_s)
        && isfinite(cfg->inverter.feedforward_gain)
        && (cfg->inverter.sample_time_s > 0.0f)
        && ((cfg->inverter.output_frequency_hz == 30.0f)
         || (cfg->inverter.output_frequency_hz == 60.0f))
        && (cfg->inverter.voltage_rms_max > 0.0f)
        && (cfg->inverter.reference_slew_v_per_s > 0.0f)
        && (cfg->inverter.voltage_qpr_kp >= 0.0f)
        && (cfg->inverter.voltage_qpr_kr >= 0.0f)
        && (cfg->inverter.voltage_qpr_bandwidth_rad_s > 0.0f)
        && ((cfg->inverter.voltage_qpr_kp
           + cfg->inverter.voltage_qpr_kr) > 0.0f)
        && (cfg->inverter.current_qpr_kp >= 0.0f)
        && (cfg->inverter.current_qpr_kr >= 0.0f)
        && (cfg->inverter.current_qpr_bandwidth_rad_s > 0.0f)
        && ((cfg->inverter.current_qpr_kp
           + cfg->inverter.current_qpr_kr) > 0.0f)
        && (cfg->inverter.current_reference_limit_a > 0.0f)
        && (cfg->inverter.command_limit_v > 0.0f)
        && (cfg->inverter.dc_voltage_min_v > 0.0f)
        && (cfg->inverter.duty_min >= 0.0f)
        && (cfg->inverter.duty_max <= 1.0f)
        && (cfg->inverter.duty_min < cfg->inverter.duty_max)
        && isfinite(cfg->rectifier.sample_time_s)
        && isfinite(cfg->rectifier.line_frequency_hz)
        && isfinite(cfg->rectifier.rms_filter_time_constant_s)
        && isfinite(cfg->rectifier.input_voltage_rms_min_v)
        && (cfg->rectifier.sample_time_s > 0.0f)
        && (cfg->rectifier.sample_time_s
            == cfg->inverter.sample_time_s)
        && (cfg->rectifier.line_frequency_hz > 0.0f)
        && (cfg->rectifier.outer_loop_divider > 0U)
        && (cfg->rectifier.rms_filter_time_constant_s > 0.0f)
        && (cfg->rectifier.input_voltage_rms_min_v > 0.0f)
        && (cfg->rectifier.dc_voltage_max_v
            > cfg->rectifier.dc_voltage_min_v)
        && (cfg->rectifier.dc_ready_tolerance_v > 0.0f)
        && (cfg->rectifier.dc_ready_confirm_samples > 0U)
        && (cfg->rectifier.dc_pi_kp >= 0.0f)
        && (cfg->rectifier.dc_pi_ki >= 0.0f)
        && (cfg->rectifier.dc_pi_kaw >= 0.0f)
        && ((cfg->rectifier.dc_pi_kp
           + cfg->rectifier.dc_pi_ki) > 0.0f)
        && (cfg->rectifier.current_qpr_kp >= 0.0f)
        && (cfg->rectifier.current_qpr_kr >= 0.0f)
        && (cfg->rectifier.current_qpr_bandwidth_rad_s > 0.0f)
        && ((cfg->rectifier.current_qpr_kp
           + cfg->rectifier.current_qpr_kr) > 0.0f)
        && (cfg->rectifier.current_rms_max_a > 0.0f)
        && (cfg->rectifier.inductor_voltage_limit_v > 0.0f)
        && (cfg->rectifier.dc_reference_slew_v_per_s > 0.0f)
        && (fabsf(cfg->rectifier.current_reference_sign) >= 0.5f)
        && (fabsf(cfg->rectifier.bridge_polarity) >= 0.5f)
        && (cfg->rectifier.notch_zero_damping >= 0.0f)
        && (cfg->rectifier.notch_pole_damping > 0.0f)
        && (cfg->rectifier.notch_zero_damping
            <= cfg->rectifier.notch_pole_damping)
        && (cfg->rectifier.duty_min >= 0.0f)
        && (cfg->rectifier.duty_max <= 1.0f)
        && (cfg->rectifier.duty_min < cfg->rectifier.duty_max)
        && isfinite(cfg->protection.dc_voltage_max_v)
        && isfinite(cfg->protection.input_current_abs_max_a)
        && isfinite(cfg->protection.phase_current_abs_max_a)
        && isfinite(cfg->protection.input_voltage_abs_max_v)
        && isfinite(cfg->protection.dc_voltage_min_run_v)
        && isfinite(cfg->protection.output_voltage_abs_max_v)
        && (cfg->protection.input_current_abs_max_a > 0.0f)
        && (cfg->protection.phase_current_abs_max_a > 0.0f)
        && (cfg->protection.input_voltage_abs_max_v > 0.0f)
        && (cfg->protection.output_voltage_abs_max_v > 0.0f)
        && (cfg->protection.dc_voltage_max_v
            > cfg->protection.dc_voltage_min_run_v)
        && (cfg->protection.stale_limit_samples > 0U)
        && (cfg->state.self_test_confirm_samples > 0U)
        && (cfg->state.ready_confirm_samples > 0U)
        && (cfg->state.discharge_confirm_samples > 0U);
}

bool BoardPower_ConfigValid(void)
{
    return BoardPower_ValidateConfig(BoardPower_GetConfig());
}
