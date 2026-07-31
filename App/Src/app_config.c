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
 * 用户已确认 ADC 极性/标定、功率级、驱动关断、保护和 1 us 死区实测完成。
 * 配置校验仍会逐项检查标定、控制参数和保护阈值，不能只靠单一标志绕过。
 */
const BoardPowerConfig g_board_power_config =
{
    .config_valid = true,
    .adc_calibrated = true,
    .gate_driver_pins_valid = true,
    .power_stage_valid = true,
    .deadtime_valid = true,
    .protection_thresholds_valid = true,
    .output_line_voltage_rms =
        APP_INVERTER_DC_VOLTAGE_DEFAULT_V
        * APP_INVERTER_OUTPUT_LINE_RMS_RATIO,
    .dc_voltage_ref = APP_INVERTER_DC_VOLTAGE_DEFAULT_V,
    .vin_diagnostic_tolerance_counts = 9U,
    .measurement =
    {
        .iin = CH_UNCALIBRATED,
        .vin = CH_UNCALIBRATED,
        /* TA 两个实测点按零点约束最小二乘折算为瞬时电流/ADC count。 */
        .ia =
        {
            .offset_count = 2084.7273f,
            .gain = 0.002919044f,
            .raw_min = 64U,
            .raw_max = 4031U
        },
        .ib =
        {
            .offset_count = 2084.7273f,
            .gain = 0.002919044f,
            .raw_min = 64U,
            .raw_max = 4031U
        },
        /* TV：10 Vpp/156 mVpp 与 20 Vpp/312 mVpp 给出相同比例。 */
        .vab =
        {
            .offset_count = 2109.5455f,
            .gain = 0.051657744f,
            .raw_min = 64U,
            .raw_max = 4031U
        },
        .vbc =
        {
            .offset_count = 2109.5455f,
            .gain = 0.051657744f,
            .raw_min = 64U,
            .raw_max = 4031U
        },
        /* 直流采样三点拟合：Vout=0.0487*Vdc+0.016 V。 */
        .vdc =
        {
            .offset_count = 19.8545f,
            .gain = 0.016547450f,
            .raw_min = 0U,
            .raw_max = 4031U
        }
    },
    .inverter =
    {
        .sample_time_s = 50.0e-6f,
        .output_frequency_hz = 60.0f,
        .voltage_rms_max =
            APP_INVERTER_DC_VOLTAGE_MAX_V
            * APP_INVERTER_OUTPUT_LINE_RMS_RATIO
            * APP_INV_SQRT3_F,
        .reference_slew_v_per_s =
            APP_INVERTER_DC_VOLTAGE_DEFAULT_V
            * APP_INVERTER_OUTPUT_LINE_RMS_RATIO
            * APP_INV_SQRT3_F,
        .feedforward_gain = 0.0f,
        .voltage_qpr_kp = 0.05f,
        .voltage_qpr_kr = 30.0f,
        .voltage_qpr_bandwidth_rad_s = 1.0f,
        .current_reference_limit_a = 3.0f,
        .current_qpr_kp = 2.5f,
        .current_qpr_kr = 30.0f,
        .current_qpr_bandwidth_rad_s = 5.0f,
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
        .phase_current_abs_max_a = 3.5f,
        .input_voltage_abs_max_v = 400.0f,
        .dc_voltage_min_run_v =
            APP_INVERTER_DC_VOLTAGE_MIN_V
            - APP_INVERTER_DC_MATCH_TOLERANCE_V,
        .dc_voltage_max_v = APP_INVERTER_DC_OVERVOLTAGE_V,
        .output_voltage_abs_max_v = 32.0f,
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
     * 即使误把config_valid改成true，逆变所需通道的零增益仍会继续硬锁RUN。
     * 其余算法参数由各模块Init再次校验。
     */
    return Measurement_InverterCalibrationValid(&cfg->measurement)
        && isfinite(cfg->output_line_voltage_rms)
        && isfinite(cfg->dc_voltage_ref)
        && (cfg->output_line_voltage_rms >= 0.0f)
        && (cfg->output_line_voltage_rms
            <= cfg->inverter.voltage_rms_max * APP_SQRT3_F)
        && (fabsf(cfg->output_line_voltage_rms
                 - cfg->dc_voltage_ref
                   * APP_INVERTER_OUTPUT_LINE_RMS_RATIO) < 1.0e-4f)
        && (cfg->dc_voltage_ref >= APP_INVERTER_DC_VOLTAGE_MIN_V)
        && (cfg->dc_voltage_ref <= APP_INVERTER_DC_VOLTAGE_MAX_V)
        && (APP_INVERTER_DC_VOLTAGE_MIN_V
            > cfg->inverter.dc_voltage_min_v)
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
