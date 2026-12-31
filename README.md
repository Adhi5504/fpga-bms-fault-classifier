# FPGA Hardware Accelerator for Battery-Fault Classification (Verilog RTL)

A gradient-boosted tree model (XGBoost, **720 trees, 6 fault classes, 51 features**)
converted into Verilog RTL and wrapped as an **AXI4-Lite IP** for a Zynq-7000 SoC
(XC7Z007S, RealDigital Blackboard).

Fault classes: Normal, Cell Imbalance, Weak Cell, Overvoltage, Undervoltage, Overtemperature.

Part of the Intelligent BMS project by Team ANS_4X, PSG iTech (Caterpillar Tech Challenge 2026).

## Architecture
The full model does not fit as pure combinational logic on the smallest Zynq, so the
generator builds a **hybrid** design:

| Path | Trees | Implementation |
|---|---|---|
| Parallel | 120 (20 rounds × 6 classes) | Combinational compare/select logic in LUTs, 1 clock |
| Sequential | 600 (100 rounds × 6 classes) | Tree nodes stored in BRAM, walked by a state machine |

Class scores from both paths are summed and the largest one is the predicted fault.
Inputs are 16-bit fixed-point values packed into 32-bit AXI registers.

```
generator/xgboost_to_verilog_v2.py   Reads the trained model JSON, writes rtl/bms_hardware_ai.v
rtl/bms_hardware_ai.v                Generated engine (parallel trees + BRAM tables + FSM)
rtl/bms_xgboost_axi.v                Hand-written AXI4-Lite slave wrapper (register map 0x00–0x94)
tb/tb_bms_hardware_ai.v              Simulation testbench
hls/bms_hls.cpp, bms_hls.h           Earlier, smaller Vivado HLS version of the classifier IP
reports/                             Vivado placed utilization + routed timing reports
```

The trained model file (`bms_xgboost_model.json`) is not included, so the generator
cannot be re-run from this repo; the generated RTL is included instead.

## Results (Vivado, XC7Z007S)

Placed utilization, full 720-tree design:

| Resource | Used | Available | % |
|---|---|---|---|
| Slice LUTs | 10,009 | 14,400 | 69.5 % |
| Block RAM tiles | 13.5 | 50 | 27 % |
| DSPs | 4 | 66 | 6 % |

Timing at 50 MHz:

| Design | Routed WNS | Status |
|---|---|---|
| Full 720-tree RTL | −20.177 ns (85 failing endpoints) | **Does not meet timing yet**; the parallel tree adder needs pipelining |
| Earlier HLS version | +11.234 ns (0 failing endpoints) | Meets timing |

Honest status: the full design is synthesised, placed and routed, but it has not yet
been run on the board, and the 50 MHz timing failure is still open.

## Next steps
- Pipeline the parallel-tree score adder to close timing at 50 MHz
- Bare-metal driver on the ARM core to read results over AXI

## Author
Adithyaa J — B.E. Electrical and Electronics Engineering (Team Lead, Intelligent BMS)
