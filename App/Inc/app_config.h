#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "inverter_control.h"
#include "power_state.h"
#include "protection.h"
#include "rectifier_control.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct control_config_t
{
    bool config_valid;
    bool adc_calibrated;
    bool gate_driver_pins_valid;
    bool power_stage_valid;
    bool deadtime_valid;
    bool protection_thresholds_valid;
    float output_line_voltage_rms;
    float dc_voltage_ref;
    uint16_t vin_diagnostic_tolerance_counts;
    MeasurementCalibration measurement;
    InverterControlConfig inverter;
    RectifierControlConfig rectifier;
    ProtectionConfig protection;
    PowerStateConfig state;
} control_config_t;

typedef control_config_t BoardPowerConfig;

extern const BoardPowerConfig g_board_power_config;

/*
 * GCC构建下GetConfig默认实现为弱符号，板级适配可覆盖它并返回已确认配置。
 * ConfigValid本身不可绕过，始终检查全部安全就绪标志、标定、增益与限幅。
 */
const BoardPowerConfig *BoardPower_GetConfig(void);
bool BoardPower_ValidateConfig(const control_config_t *cfg);
bool BoardPower_ConfigValid(void);

#ifdef __cplusplus
}
#endif

#endif
