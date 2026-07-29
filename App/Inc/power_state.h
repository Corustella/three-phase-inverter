#ifndef POWER_STATE_H
#define POWER_STATE_H

#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint16_t self_test_confirm_samples;
    uint16_t ready_confirm_samples;
    uint16_t discharge_confirm_samples;
} PowerStateConfig;

typedef struct
{
    bool start_request;
    bool stop_request;
    bool reset_fault_request;
    bool precharge_done;
    bool phase_ready;
    bool measurement_valid;
    bool discharge_done;
    bool board_config_valid;
    uint32_t active_faults;
    uint32_t latched_faults;
} PowerStateInput;

typedef struct
{
    app_state_t state;
    uint16_t confirm_count;
    bool pwm_allowed;
} PowerStateMachine;

void PowerState_Init(PowerStateMachine *machine);
void PowerState_Step(PowerStateMachine *machine,
                     const PowerStateConfig *cfg,
                     const PowerStateInput *input);

#ifdef __cplusplus
}
#endif

#endif
