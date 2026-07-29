#ifndef MEASUREMENT_H
#define MEASUREMENT_H

#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float offset_count;
    float gain;
    uint16_t raw_min;
    uint16_t raw_max;
} ChannelCalibration;

typedef struct
{
    ChannelCalibration iin;
    ChannelCalibration vin;
    ChannelCalibration ia;
    ChannelCalibration ib;
    ChannelCalibration vab;
    ChannelCalibration vbc;
    ChannelCalibration vdc;
} MeasurementCalibration;

bool Measurement_CalibrationValid(const MeasurementCalibration *cal);
/*
 * pairs[rank]低16位ADC1、高16位ADC2；rank依次为
 * Iin/Vin、Ia/Ib、Vab/Vbc、Vdc/Vin诊断。
 */
bool Measurement_UnpackDualAdcPairs(const uint32_t pairs[4],
                                    uint32_t sequence,
                                    uint16_t vin_tolerance_counts,
                                    AdcRawFrame *out);
bool Measurement_Convert(const MeasurementCalibration *cal,
                         const AdcRawFrame *raw,
                         Measurements *out);
AlphaBeta Measurement_VoltageAlphaBeta(const Measurements *m);
AlphaBeta Measurement_CurrentAlphaBeta(const Measurements *m);

#ifdef __cplusplus
}
#endif

#endif
