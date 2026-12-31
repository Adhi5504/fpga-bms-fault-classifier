#ifndef INTELLIGENT_BMS_H
#define INTELLIGENT_BMS_H

#include <ap_int.h>

typedef float data_t;

// Top-Level Intelligent BMS Vitis HLS Function Prototype
void intelligent_bms_hls(
    data_t voltage,
    data_t current,
    data_t temperature,
    data_t soc,
    data_t cell_v0, data_t cell_v1, data_t cell_v2, data_t cell_v3,
    data_t cell_v4, data_t cell_v5, data_t cell_v6, data_t cell_v7,
    ap_uint<4> *fault_code,
    ap_uint<1> *trip_signal,
    data_t *risk_score
);

#endif // INTELLIGENT_BMS_H
