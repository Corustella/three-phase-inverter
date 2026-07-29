#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    InverterControl inverter;
    RectifierControl rectifier;
    Protection protection;
    PowerStateMachine state;
    const BoardPowerConfig *cfg;
    app_mode_t mode;
    uint16_t mode0_dc_ready_count;
    bool mode0_inverter_ready;
    bool initialized;
} AppControl;

bool AppControl_Init(AppControl *app);
void AppControl_Reset(AppControl *app);
bool AppControl_SetMode(AppControl *app, app_mode_t mode);
bool AppControl_Step(AppControl *app,
                     const AdcRawFrame *raw,
                     const AppCommand *command,
                     AppOutput *out);

/*
 * 面向Core适配层的冻结接口。实现不引用HAL；DMA回调只需提交一帧数据，
 * 再调用20 kHz快环，最后读取归一化占空比命令。
 */
void App_Init(void);
bool App_RequestMode(app_mode_t mode);
void App_RequestStart(void);
void App_RequestStop(void);
/*
 * adc_cdr_pairs[rank]：低16位为ADC1结果，高16位为ADC2结果；
 * sequence由DMA完整帧计数器传入。固定rank映射见app_control.c。
 */
bool App_ApplyAdcPairs(const uint32_t adc_cdr_pairs[4],
                       uint32_t sequence);
bool App_ApplyAdcSamples(const uint16_t adc_samples[8],
                         uint32_t sequence);
void App_FastStep20kHz(void);
void App_BackgroundTask(void);
void App_TripFromISR(fault_flags_t faults);
const AppPwmCommand *App_GetPwmCommand(void);
const AppStatus *App_GetStatus(void);
bool App_SetOutputFrequency(uint16_t frequency_hz);
/* line_rms为三相线电压RMS，内部换算为相电压RMS=line_rms/sqrt(3)。 */
bool App_SetOutputLineVoltageReference(float line_rms);
bool App_SetDcVoltageReference(float volts);
void App_ResetFault(void);

/* 板级适配层可在预充/锁相状态变化时调用。 */
void App_SetPrechargeDone(bool done);
void App_SetPhaseReady(bool ready);

#ifdef __cplusplus
}
#endif

#endif
