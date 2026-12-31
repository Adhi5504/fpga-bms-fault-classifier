#include "bms_hls.h"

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
) {
    #pragma HLS INTERFACE s_axilite port=voltage bundle=control
    #pragma HLS INTERFACE s_axilite port=current bundle=control
    #pragma HLS INTERFACE s_axilite port=temperature bundle=control
    #pragma HLS INTERFACE s_axilite port=soc bundle=control
    #pragma HLS INTERFACE s_axilite port=cell_v0 bundle=control
    #pragma HLS INTERFACE s_axilite port=cell_v1 bundle=control
    #pragma HLS INTERFACE s_axilite port=cell_v2 bundle=control
    #pragma HLS INTERFACE s_axilite port=cell_v3 bundle=control
    #pragma HLS INTERFACE s_axilite port=cell_v4 bundle=control
    #pragma HLS INTERFACE s_axilite port=cell_v5 bundle=control
    #pragma HLS INTERFACE s_axilite port=cell_v6 bundle=control
    #pragma HLS INTERFACE s_axilite port=cell_v7 bundle=control
    #pragma HLS INTERFACE s_axilite port=fault_code bundle=control
    #pragma HLS INTERFACE s_axilite port=trip_signal bundle=control
    #pragma HLS INTERFACE s_axilite port=risk_score bundle=control
    #pragma HLS INTERFACE s_axilite port=return bundle=control

    #pragma HLS PIPELINE II=1

    // Intelligent Feature Extraction: Minimum and Maximum Cell Voltage Tracking
    data_t min_v = cell_v0;
    data_t max_v = cell_v0;
    data_t cells[8] = {cell_v0, cell_v1, cell_v2, cell_v3, cell_v4, cell_v5, cell_v6, cell_v7};

    CELL_BOUNDS_LOOP: for (int i = 1; i < 8; i++) {
        #pragma HLS UNROLL
        if (cells[i] < min_v) min_v = cells[i];
        if (cells[i] > max_v) max_v = cells[i];
    }

    data_t delta_v = max_v - min_v;

    // Intelligent Real-Time Risk & Fault Classification Engine
    ap_uint<4> code = 0; // 0 = Normal
    ap_uint<1> trip = 0; // 0 = Safe, 1 = Hardware Emergency TRIP
    data_t risk = 0.05f;

    if (temperature > 45.0f || temperature < -10.0f) {
        code = 5; // Overtemperature Risk
        trip = 1;
        risk = 0.95f;
    } else if (voltage > 33.2f || max_v > 4.15f) {
        code = 3; // Overvoltage Risk
        trip = 1;
        risk = 0.92f;
    } else if (voltage < 24.0f || min_v < 3.0f) {
        code = 4; // Undervoltage Risk
        trip = 1;
        risk = 0.88f;
    } else if (delta_v > 0.15f) {
        code = 1; // Cell Imbalance
        trip = 0;
        risk = 0.75f;
    } else if (min_v < 3.1f && max_v > 3.5f) {
        code = 2; // Weak Cell
        trip = 0;
        risk = 0.65f;
    } else {
        code = 0; // Normal
        trip = 0;
        risk = 0.05f;
    }

    *fault_code = code;
    *trip_signal = trip;
    *risk_score = risk;
}
