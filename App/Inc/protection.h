#ifndef PROTECTION_H
#define PROTECTION_H

#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

enum
{
    PROTECTION_FAULT_NONE             = 0UL,
    PROTECTION_FAULT_MEASUREMENT      = 1UL << 0,
    PROTECTION_FAULT_SAMPLE_STALE     = 1UL << 1,
    PROTECTION_FAULT_INPUT_OVERCURRENT = 1UL << 2,
    PROTECTION_FAULT_PHASE_OVERCURRENT = 1UL << 3,
    PROTECTION_FAULT_INPUT_OVERVOLTAGE = 1UL << 4,
    PROTECTION_FAULT_DC_OVERVOLTAGE    = 1UL << 5,
    PROTECTION_FAULT_DC_UNDERVOLTAGE   = 1UL << 6,
    PROTECTION_FAULT_OUTPUT_OVERVOLTAGE = 1UL << 7,
    PROTECTION_FAULT_EXTERNAL          = 1UL << 8,
    PROTECTION_FAULT_LOOP_OVERRUN      = 1UL << 9,
    PROTECTION_FAULT_CONTROL           = 1UL << 10
};

typedef struct
{
    float input_current_abs_max_a;
    float phase_current_abs_max_a;
    float input_voltage_abs_max_v;
    float dc_voltage_min_run_v;
    float dc_voltage_max_v;
    float output_voltage_abs_max_v;
    uint16_t stale_limit_samples;
} ProtectionConfig;

typedef struct
{
    uint32_t active_faults;
    uint32_t latched_faults;
    uint32_t last_sequence;
    uint16_t stale_count;
    bool sequence_seen;
} Protection;

void Protection_Init(Protection *protection);
uint32_t Protection_Evaluate(Protection *protection,
                             const ProtectionConfig *cfg,
                             const Measurements *measurement,
                             bool run_expected,
                             bool external_fault,
                             bool loop_overrun);
void Protection_ForceFault(Protection *protection, uint32_t faults);
bool Protection_ClearLatched(Protection *protection);

#ifdef __cplusplus
}
#endif

#endif
