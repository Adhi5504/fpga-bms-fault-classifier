#!/usr/bin/env python3
"""
XGBoost-to-Verilog HYBRID Compiler (v2)
=========================================
Compiles the ENTIRE 720-tree XGBoost model onto the Zynq XC7Z007S using a
hybrid architecture:
  - First N rounds: PARALLEL combinational logic (instant, 1 clock cycle)
  - Remaining rounds: SEQUENTIAL BRAM-based state machine (fast, ~120us)

This gives 100% model coverage on the smallest Zynq chip!

Team ANS_4X | PSGiTech | Caterpillar Tech Challenge 2026
"""

import json
import os
import sys
import shutil
from datetime import datetime

# ── Configuration ──
MODEL_PATH = os.path.join(os.path.dirname(__file__), "..", "models", "bms_xgboost_model.json")
OUTPUT_PATH = os.path.join(os.path.dirname(__file__), "..", "vivado_proj",
                           "intelligent_bms_fpga", "intelligent_bms_fpga.srcs",
                           "sources_1", "new", "bms_hardware_ai.v")

NUM_CLASSES = 6
NUM_ROUNDS_PARALLEL = 20   # 120 trees in instant parallel logic (~70% LUT target)
NUM_ROUNDS_TOTAL = 120     # 720 trees total (all of them)
NUM_ROUNDS_SEQUENTIAL = NUM_ROUNDS_TOTAL - NUM_ROUNDS_PARALLEL  # 100 rounds in BRAM

NUM_TREES_PARALLEL = NUM_ROUNDS_PARALLEL * NUM_CLASSES      # 120
NUM_TREES_SEQUENTIAL = NUM_ROUNDS_SEQUENTIAL * NUM_CLASSES  # 600
NUM_TREES_TOTAL = NUM_ROUNDS_TOTAL * NUM_CLASSES            # 720

CLASS_NAMES = ["Normal", "CellImbalance", "WeakCell", "Overvoltage", "Undervoltage", "Overtemperature"]

FEATURES = [
    "voltage", "current", "temperature", "soc",
    "ntc1", "ntc2", "ntc3", "ntc4",
    "cell_v1", "cell_v2", "cell_v3", "cell_v4",
    "cell_v5", "cell_v6", "cell_v7", "cell_v8",
    "delta_v", "cell_max", "cell_min", "cell_mean",
    "cell_std", "cell_range",
    "dv_dt", "dtemp_dt", "dsoc_dt", "dvoltage_dt",
    "rolling_mean_voltage", "rolling_std_voltage",
    "rolling_mean_temperature", "rolling_std_temperature",
    "cell_drop_rate_1", "cell_rise_rate_1",
    "cell_drop_rate_2", "cell_rise_rate_2",
    "cell_drop_rate_3", "cell_rise_rate_3",
    "cell_drop_rate_4", "cell_rise_rate_4",
    "cell_drop_rate_5", "cell_rise_rate_5",
    "cell_drop_rate_6", "cell_rise_rate_6",
    "cell_drop_rate_7", "cell_rise_rate_7",
    "cell_drop_rate_8", "cell_rise_rate_8",
    "mode_ACCEL", "mode_CRUISE", "mode_DECEL", "mode_IDLE",
    "ntc_spread"
]


def load_model():
    with open(MODEL_PATH, "r") as f:
        data = json.load(f)
    trees = data["learner"]["gradient_booster"]["model"]["trees"]
    base_score_str = data["learner"]["learner_model_param"]["base_score"]
    base_scores = [float(x) for x in base_score_str.strip("[]").split(",")]
    return trees, base_scores


def float_to_fixed(val, scale=10000):
    return int(round(val * scale))


def signed_verilog(val, width=20):
    """Return a properly formatted signed Verilog constant."""
    if val < 0:
        return f"-{width}'sd{-val}"
    else:
        return f"{width}'sd{val}"


def generate_parallel_tree(tree_idx, tree, indent="    "):
    """Generate combinational if/else Verilog for one decision tree."""
    left_children = tree["left_children"]
    right_children = tree["right_children"]
    split_indices = tree["split_indices"]
    split_conditions = tree["split_conditions"]
    base_weights = tree["base_weights"]
    lines = []
    output_name = f"tree_{tree_idx}_leaf"

    def traverse(node_id, depth):
        prefix = indent + "    " * depth
        if left_children[node_id] == -1:
            weight_fixed = float_to_fixed(base_weights[node_id])
            lines.append(f"{prefix}{output_name} = {signed_verilog(weight_fixed)}; // w={base_weights[node_id]:.4f}")
        else:
            feat_idx = split_indices[node_id]
            thresh_fixed = float_to_fixed(split_conditions[node_id])
            fname = FEATURES[feat_idx] if feat_idx < len(FEATURES) else f"feat_{feat_idx}"
            lines.append(f"{prefix}if (feat_scaled[{feat_idx}] < {signed_verilog(thresh_fixed)}) begin")
            traverse(left_children[node_id], depth + 1)
            lines.append(f"{prefix}end else begin")
            traverse(right_children[node_id], depth + 1)
            lines.append(f"{prefix}end")

    traverse(0, 0)
    return output_name, lines


def flatten_sequential_trees(trees, start_idx, count):
    """
    Flatten 'count' trees starting at 'start_idx' into a single node array.
    Returns: (nodes_list, tree_roots_list)
      nodes_list: list of dicts with is_leaf, feat_idx, threshold, left, right, weight
      tree_roots_list: list of root node addresses (one per tree)
    """
    nodes = []
    roots = []
    
    for ti in range(start_idx, start_idx + count):
        tree = trees[ti]
        left_children = tree["left_children"]
        right_children = tree["right_children"]
        split_indices = tree["split_indices"]
        split_conditions = tree["split_conditions"]
        base_weights = tree["base_weights"]
        num_nodes = len(left_children)
        
        base_addr = len(nodes)  # where this tree's nodes start in the global array
        roots.append(base_addr)
        
        for ni in range(num_nodes):
            is_leaf = (left_children[ni] == -1)
            if is_leaf:
                nodes.append({
                    'is_leaf': True,
                    'feat_idx': 0,
                    'threshold': 0,
                    'left': 0,
                    'right': 0,
                    'weight': float_to_fixed(base_weights[ni])
                })
            else:
                nodes.append({
                    'is_leaf': False,
                    'feat_idx': split_indices[ni],
                    'threshold': float_to_fixed(split_conditions[ni]),
                    'left': base_addr + left_children[ni],
                    'right': base_addr + right_children[ni],
                    'weight': 0
                })
    
    return nodes, roots


def pack_node_word_a(node):
    """Pack node into 32-bit Word A: {is_leaf[31], feat_idx[30:25], unused[24:20], value[19:0]}"""
    is_leaf = 1 if node['is_leaf'] else 0
    feat_idx = node['feat_idx'] & 0x3F
    # For threshold/weight: clamp to 20-bit signed range
    val = node['threshold'] if not node['is_leaf'] else node['weight']
    val = max(-524288, min(524287, val))  # 20-bit signed range
    val_bits = val & 0xFFFFF  # 20-bit two's complement
    word = (is_leaf << 31) | (feat_idx << 25) | val_bits
    return word


def pack_node_word_b(node):
    """Pack node into 32-bit Word B: {unused[31:30], left[29:15], right[14:0]}"""
    left = node['left'] & 0x7FFF
    right = node['right'] & 0x7FFF
    word = (left << 15) | right
    return word


def generate_verilog(trees, base_scores):
    now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    
    # Count nodes for parallel section
    par_nodes = sum(len(trees[i]["left_children"]) for i in range(NUM_TREES_PARALLEL))
    par_leaves = sum(1 for i in range(NUM_TREES_PARALLEL) for l in trees[i]["left_children"] if l == -1)
    par_splits = par_nodes - par_leaves
    
    # Flatten sequential trees
    seq_nodes, seq_roots = flatten_sequential_trees(trees, NUM_TREES_PARALLEL, NUM_TREES_SEQUENTIAL)
    seq_total = len(seq_nodes)
    seq_leaves = sum(1 for n in seq_nodes if n['is_leaf'])
    seq_splits = seq_total - seq_leaves
    
    total_nodes = par_nodes + seq_total
    
    print(f"  Parallel: {NUM_TREES_PARALLEL} trees, {par_nodes} nodes ({par_splits} splits + {par_leaves} leaves)")
    print(f"  Sequential: {NUM_TREES_SEQUENTIAL} trees, {seq_total} nodes ({seq_splits} splits + {seq_leaves} leaves)")
    print(f"  BRAM needed: {seq_total * 8 / 1024:.1f} KB (chip has 225 KB)")
    
    v = []
    
    # ═══════════════════════════════════════════════════════════════
    # HEADER
    # ═══════════════════════════════════════════════════════════════
    v.append(f"`timescale 1ns / 1ps")
    v.append(f"")
    v.append(f"// ============================================================================")
    v.append(f"//  XGBOOST HYBRID HARDWARE ACCELERATOR — FULL 720-TREE MODEL")
    v.append(f"//  Generated: {now}")
    v.append(f"//  Source Model: bms_xgboost_model.json")
    v.append(f"//  FULL Model: {NUM_TREES_TOTAL} trees, {NUM_ROUNDS_TOTAL} rounds, {NUM_CLASSES} classes, {len(FEATURES)} features")
    v.append(f"//")
    v.append(f"//  HYBRID ARCHITECTURE:")
    v.append(f"//    Parallel Path: {NUM_TREES_PARALLEL} trees ({NUM_ROUNDS_PARALLEL} rounds) — combinational LUTs — 1 clock cycle")
    v.append(f"//    Sequential Path: {NUM_TREES_SEQUENTIAL} trees ({NUM_ROUNDS_SEQUENTIAL} rounds) — BRAM state machine — ~{seq_total * 2 // 50} us")
    v.append(f"//    Total: {NUM_TREES_TOTAL} trees, {total_nodes} nodes = 100% of trained model")
    v.append(f"//")
    v.append(f"//  Team ANS_4X | PSGiTech | Caterpillar Tech Challenge 2026")
    v.append(f"// ============================================================================")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # MODULE PORTS
    # ═══════════════════════════════════════════════════════════════
    v.append(f"module bms_hardware_ai (")
    v.append(f"    input  wire        clk,")
    v.append(f"    input  wire        rst_n,")
    v.append(f"")
    v.append(f"    // Sensor Inputs (scaled integer fixed-point)")
    v.append(f"    input  wire [15:0] voltage_x100,")
    v.append(f"    input  wire [15:0] current_x100,")
    v.append(f"    input  wire [15:0] temp_x10,")
    v.append(f"    input  wire [15:0] soc_x100,")
    for i in range(1, 9):
        comma = "," if i < 8 else ","
        v.append(f"    input  wire [15:0] cell_v{i}_x1000{comma}")
    v.append(f"")
    v.append(f"    // AI Outputs")
    v.append(f"    output reg  [15:0] risk_x100,")
    v.append(f"    output reg  [3:0]  fault_code,")
    v.append(f"    output reg         trip_signal,")
    v.append(f"    output reg  [15:0] severity_x100,")
    v.append(f"    output reg  [15:0] confidence_x100,")
    v.append(f"    output reg  [2:0]  risk_level,")
    v.append(f"    output reg         safety_override,")
    v.append(f"    output reg  [15:0] delta_v_x1000,")
    v.append(f"    output reg  [15:0] cell_max_x1000,")
    v.append(f"    output reg  [15:0] cell_min_x1000")
    v.append(f");")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # STAGE 1: FEATURE ENGINEERING (same as v1)
    # ═══════════════════════════════════════════════════════════════
    v.append(f"    // ================================================================")
    v.append(f"    //  STAGE 1: FEATURE ENGINEERING")
    v.append(f"    // ================================================================")
    v.append(f"")
    v.append(f"    wire [15:0] max_01 = (cell_v1_x1000 > cell_v2_x1000) ? cell_v1_x1000 : cell_v2_x1000;")
    v.append(f"    wire [15:0] max_23 = (cell_v3_x1000 > cell_v4_x1000) ? cell_v3_x1000 : cell_v4_x1000;")
    v.append(f"    wire [15:0] max_45 = (cell_v5_x1000 > cell_v6_x1000) ? cell_v5_x1000 : cell_v6_x1000;")
    v.append(f"    wire [15:0] max_67 = (cell_v7_x1000 > cell_v8_x1000) ? cell_v7_x1000 : cell_v8_x1000;")
    v.append(f"    wire [15:0] min_01 = (cell_v1_x1000 < cell_v2_x1000) ? cell_v1_x1000 : cell_v2_x1000;")
    v.append(f"    wire [15:0] min_23 = (cell_v3_x1000 < cell_v4_x1000) ? cell_v3_x1000 : cell_v4_x1000;")
    v.append(f"    wire [15:0] min_45 = (cell_v5_x1000 < cell_v6_x1000) ? cell_v5_x1000 : cell_v6_x1000;")
    v.append(f"    wire [15:0] min_67 = (cell_v7_x1000 < cell_v8_x1000) ? cell_v7_x1000 : cell_v8_x1000;")
    v.append(f"    wire [15:0] max_0123 = (max_01 > max_23) ? max_01 : max_23;")
    v.append(f"    wire [15:0] max_4567 = (max_45 > max_67) ? max_45 : max_67;")
    v.append(f"    wire [15:0] min_0123 = (min_01 < min_23) ? min_01 : min_23;")
    v.append(f"    wire [15:0] min_4567 = (min_45 < min_67) ? min_45 : min_67;")
    v.append(f"    wire [15:0] feat_cell_max = (max_0123 > max_4567) ? max_0123 : max_4567;")
    v.append(f"    wire [15:0] feat_cell_min = (min_0123 < min_4567) ? min_0123 : min_4567;")
    v.append(f"    wire [15:0] feat_delta_v  = feat_cell_max - feat_cell_min;")
    v.append(f"    wire [18:0] cell_sum = cell_v1_x1000 + cell_v2_x1000 + cell_v3_x1000 + cell_v4_x1000")
    v.append(f"                         + cell_v5_x1000 + cell_v6_x1000 + cell_v7_x1000 + cell_v8_x1000;")
    v.append(f"    wire [15:0] feat_cell_mean = cell_sum[18:3];")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # SCALED FEATURE BUS
    # ═══════════════════════════════════════════════════════════════
    v.append(f"    // ================================================================")
    v.append(f"    //  SCALED FEATURE BUS (51 features, 20-bit signed fixed-point)")
    v.append(f"    // ================================================================")
    v.append(f"    wire signed [19:0] feat_scaled [0:50];")
    v.append(f"")
    v.append(f"    assign feat_scaled[ 0] = voltage_x100 * 100;")
    v.append(f"    assign feat_scaled[ 1] = current_x100 * 100;")
    v.append(f"    assign feat_scaled[ 2] = temp_x10 * 1000;")
    v.append(f"    assign feat_scaled[ 3] = soc_x100 * 100;")
    v.append(f"    assign feat_scaled[ 4] = temp_x10 * 1000;    // ntc1")
    v.append(f"    assign feat_scaled[ 5] = temp_x10 * 1000;    // ntc2")
    v.append(f"    assign feat_scaled[ 6] = temp_x10 * 1000;    // ntc3")
    v.append(f"    assign feat_scaled[ 7] = temp_x10 * 1000;    // ntc4")
    for i in range(8, 16):
        v.append(f"    assign feat_scaled[{i:2d}] = cell_v{i-7}_x1000 * 10;   // cell_v{i-7}")
    v.append(f"    assign feat_scaled[16] = feat_delta_v * 10;        // delta_v")
    v.append(f"    assign feat_scaled[17] = feat_cell_max * 10;       // cell_max")
    v.append(f"    assign feat_scaled[18] = feat_cell_min * 10;       // cell_min")
    v.append(f"    assign feat_scaled[19] = feat_cell_mean * 10;      // cell_mean")
    v.append(f"    assign feat_scaled[20] = 20'sd0;                   // cell_std")
    v.append(f"    assign feat_scaled[21] = feat_delta_v * 10;        // cell_range")
    for i in range(22, 51):
        fname = FEATURES[i] if i < len(FEATURES) else f"reserved_{i}"
        v.append(f"    assign feat_scaled[{i:2d}] = 20'sd0;                   // {fname}")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # FEATURE MUX for sequential engine
    # ═══════════════════════════════════════════════════════════════
    v.append(f"    // ================================================================")
    v.append(f"    //  FEATURE MUX — for sequential BRAM engine")
    v.append(f"    // ================================================================")
    v.append(f"    reg [5:0] mux_feat_idx;")
    v.append(f"    reg signed [19:0] mux_feat_val;")
    v.append(f"    always @(*) begin")
    v.append(f"        case (mux_feat_idx)")
    for i in range(51):
        v.append(f"            6'd{i}: mux_feat_val = feat_scaled[{i}];")
    v.append(f"            default: mux_feat_val = 20'sd0;")
    v.append(f"        endcase")
    v.append(f"    end")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # STAGE 2A: PARALLEL ENSEMBLE (120 trees)
    # ═══════════════════════════════════════════════════════════════
    v.append(f"    // ================================================================")
    v.append(f"    //  STAGE 2A: PARALLEL ENSEMBLE — {NUM_TREES_PARALLEL} trees, instant")
    v.append(f"    //  {NUM_ROUNDS_PARALLEL} boosting rounds x {NUM_CLASSES} classes")
    v.append(f"    // ================================================================")
    v.append(f"")
    
    for ti in range(NUM_TREES_PARALLEL):
        tree = trees[ti]
        cls = ti % NUM_CLASSES
        rnd = ti // NUM_CLASSES
        num_nodes = len(tree["left_children"])
        num_leaves = sum(1 for l in tree["left_children"] if l == -1)
        num_splits = num_nodes - num_leaves
        
        v.append(f"    // Tree {ti}: Round {rnd}, Class {cls} ({CLASS_NAMES[cls]}) — {num_nodes} nodes")
        output_name, tree_lines = generate_parallel_tree(ti, tree)
        v.append(f"    reg signed [19:0] {output_name};")
        v.append(f"    always @(*) begin")
        v.append(f"        {output_name} = 20'sd0;")
        for line in tree_lines:
            v.append(line)
        v.append(f"    end")
        v.append(f"")
    
    # ── Parallel margin sums ──
    v.append(f"    // ================================================================")
    v.append(f"    //  PARALLEL MARGIN SUMS (base_score + parallel tree leaves)")
    v.append(f"    // ================================================================")
    for cls in range(NUM_CLASSES):
        base_fixed = float_to_fixed(base_scores[cls])
        tree_indices = [ti for ti in range(NUM_TREES_PARALLEL) if ti % NUM_CLASSES == cls]
        terms = [f"tree_{ti}_leaf" for ti in tree_indices]
        terms_str = " + ".join(terms)
        v.append(f"    wire signed [31:0] par_margin_{cls} = {signed_verilog(base_fixed, 32)} + {terms_str};")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # STAGE 2B: SEQUENTIAL ENSEMBLE — BRAM + State Machine
    # ═══════════════════════════════════════════════════════════════
    v.append(f"    // ================================================================")
    v.append(f"    //  STAGE 2B: SEQUENTIAL ENSEMBLE — {NUM_TREES_SEQUENTIAL} trees in BRAM")
    v.append(f"    //  {seq_total} nodes stored in Block RAM ({seq_total * 8 / 1024:.1f} KB)")
    v.append(f"    //  State machine walks each tree from root to leaf")
    v.append(f"    // ================================================================")
    v.append(f"")
    
    # ── BRAM A: node metadata ──
    v.append(f"    // BRAM A: {{is_leaf[31], feat_idx[30:25], unused[24:20], value[19:0]}}")
    v.append(f"    // value = threshold (split) or leaf_weight (leaf)")
    v.append(f"    (* ram_style = \"block\" *) reg [31:0] bram_a [0:{seq_total - 1}];")
    v.append(f"")
    v.append(f"    initial begin")
    for i, node in enumerate(seq_nodes):
        word = pack_node_word_a(node)
        v.append(f"        bram_a[{i}] = 32'h{word:08X};")
    v.append(f"    end")
    v.append(f"")
    
    # ── BRAM B: child pointers ──
    v.append(f"    // BRAM B: {{unused[31:30], left_child[29:15], right_child[14:0]}}")
    v.append(f"    (* ram_style = \"block\" *) reg [31:0] bram_b [0:{seq_total - 1}];")
    v.append(f"")
    v.append(f"    initial begin")
    for i, node in enumerate(seq_nodes):
        word = pack_node_word_b(node)
        v.append(f"        bram_b[{i}] = 32'h{word:08X};")
    v.append(f"    end")
    v.append(f"")
    
    # ── Tree root table ──
    v.append(f"    // Tree root table: {NUM_TREES_SEQUENTIAL} entries")
    v.append(f"    reg [14:0] tree_roots [0:{NUM_TREES_SEQUENTIAL - 1}];")
    v.append(f"")
    v.append(f"    initial begin")
    for i, root in enumerate(seq_roots):
        v.append(f"        tree_roots[{i}] = 15'd{root};")
    v.append(f"    end")
    v.append(f"")
    
    # ── State machine signals ──
    v.append(f"    // Sequential engine state machine")
    v.append(f"    localparam S_LOAD_ROOT = 3'd0,")
    v.append(f"               S_WAIT_BRAM = 3'd1,")
    v.append(f"               S_PROCESS   = 3'd2,")
    v.append(f"               S_ARGMAX    = 3'd3,")
    v.append(f"               S_DONE      = 3'd4;")
    v.append(f"")
    v.append(f"    reg [2:0]  seq_state;")
    v.append(f"    reg [9:0]  seq_tree_id;         // 0 to {NUM_TREES_SEQUENTIAL - 1}")
    v.append(f"    reg [14:0] seq_node_addr;")
    v.append(f"    reg signed [31:0] seq_margin [0:5];  // accumulated sequential margins")
    v.append(f"    reg seq_done;")
    v.append(f"")
    
    # ── BRAM read registers ──
    v.append(f"    // BRAM read port (1-cycle latency)")
    v.append(f"    reg [31:0] bram_a_rd, bram_b_rd;")
    v.append(f"    always @(posedge clk) begin")
    v.append(f"        bram_a_rd <= bram_a[seq_node_addr];")
    v.append(f"        bram_b_rd <= bram_b[seq_node_addr];")
    v.append(f"    end")
    v.append(f"")
    
    # ── Decode BRAM output ──
    v.append(f"    // Decode BRAM read data")
    v.append(f"    wire        rd_is_leaf  = bram_a_rd[31];")
    v.append(f"    wire [5:0]  rd_feat_idx = bram_a_rd[30:25];")
    v.append(f"    wire signed [19:0] rd_value = bram_a_rd[19:0]; // threshold or leaf weight")
    v.append(f"    wire [14:0] rd_left     = bram_b_rd[29:15];")
    v.append(f"    wire [14:0] rd_right    = bram_b_rd[14:0];")
    v.append(f"")
    
    # ── Class index for accumulation ──
    v.append(f"    wire [2:0] seq_class_id = seq_tree_id % {NUM_CLASSES};")
    v.append(f"")
    
    # ── State machine ──
    v.append(f"    // Sequential engine state machine")
    v.append(f"    always @(posedge clk or negedge rst_n) begin")
    v.append(f"        if (!rst_n) begin")
    v.append(f"            seq_state <= S_LOAD_ROOT;")
    v.append(f"            seq_tree_id <= 10'd0;")
    v.append(f"            seq_node_addr <= 15'd0;")
    v.append(f"            seq_done <= 1'b0;")
    v.append(f"            seq_margin[0] <= 32'sd0; seq_margin[1] <= 32'sd0; seq_margin[2] <= 32'sd0;")
    v.append(f"            seq_margin[3] <= 32'sd0; seq_margin[4] <= 32'sd0; seq_margin[5] <= 32'sd0;")
    v.append(f"        end else begin")
    v.append(f"            case (seq_state)")
    v.append(f"")
    v.append(f"                S_LOAD_ROOT: begin")
    v.append(f"                    seq_node_addr <= tree_roots[seq_tree_id];")
    v.append(f"                    seq_state <= S_WAIT_BRAM;")
    v.append(f"                end")
    v.append(f"")
    v.append(f"                S_WAIT_BRAM: begin")
    v.append(f"                    // 1-cycle BRAM read latency")
    v.append(f"                    mux_feat_idx <= bram_a[seq_node_addr][30:25]; // pre-fetch feature")
    v.append(f"                    seq_state <= S_PROCESS;")
    v.append(f"                end")
    v.append(f"")
    v.append(f"                S_PROCESS: begin")
    v.append(f"                    if (rd_is_leaf) begin")
    v.append(f"                        // Leaf node: accumulate weight into class margin")
    v.append(f"                        case (seq_class_id)")
    for cls in range(NUM_CLASSES):
        v.append(f"                            3'd{cls}: seq_margin[{cls}] <= seq_margin[{cls}] + {{{{12{{rd_value[19]}}}}, rd_value}};")
    v.append(f"                        endcase")
    v.append(f"")
    v.append(f"                        // Next tree or done?")
    v.append(f"                        if (seq_tree_id == 10'd{NUM_TREES_SEQUENTIAL - 1}) begin")
    v.append(f"                            seq_state <= S_DONE;")
    v.append(f"                            seq_done <= 1'b1;")
    v.append(f"                        end else begin")
    v.append(f"                            seq_tree_id <= seq_tree_id + 10'd1;")
    v.append(f"                            seq_state <= S_LOAD_ROOT;")
    v.append(f"                        end")
    v.append(f"                    end else begin")
    v.append(f"                        // Split node: compare feature and follow child")
    v.append(f"                        if (mux_feat_val < rd_value)")
    v.append(f"                            seq_node_addr <= rd_left;")
    v.append(f"                        else")
    v.append(f"                            seq_node_addr <= rd_right;")
    v.append(f"                        seq_state <= S_WAIT_BRAM;")
    v.append(f"                    end")
    v.append(f"                end")
    v.append(f"")
    v.append(f"                S_DONE: begin")
    v.append(f"                    // Stay done until reset")
    v.append(f"                    seq_done <= 1'b1;")
    v.append(f"                end")
    v.append(f"")
    v.append(f"            endcase")
    v.append(f"        end")
    v.append(f"    end")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # STAGE 3: COMBINED MARGIN = PARALLEL + SEQUENTIAL
    # ═══════════════════════════════════════════════════════════════
    v.append(f"    // ================================================================")
    v.append(f"    //  STAGE 3: COMBINED MARGINS (parallel + sequential)")
    v.append(f"    // ================================================================")
    for cls in range(NUM_CLASSES):
        v.append(f"    wire signed [31:0] total_margin_{cls} = par_margin_{cls} + seq_margin[{cls}];")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # STAGE 4: ARGMAX
    # ═══════════════════════════════════════════════════════════════
    v.append(f"    // ================================================================")
    v.append(f"    //  STAGE 4: ARGMAX — Winner-Takes-All Classification")
    v.append(f"    // ================================================================")
    v.append(f"    reg [3:0]  winner_class;")
    v.append(f"    reg signed [31:0] winner_margin;")
    v.append(f"    always @(*) begin")
    v.append(f"        winner_class  = 4'd0;")
    v.append(f"        winner_margin = total_margin_0;")
    for cls in range(1, NUM_CLASSES):
        v.append(f"        if (total_margin_{cls} > winner_margin) begin winner_class = 4'd{cls}; winner_margin = total_margin_{cls}; end")
    v.append(f"    end")
    v.append(f"")
    
    # ── Confidence ──
    v.append(f"    wire [15:0] winner_conf = (winner_margin < 0) ? 16'd0 :")
    v.append(f"                              (winner_margin > 32'sd10000) ? 16'd10000 :")
    v.append(f"                              winner_margin[15:0];")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # STAGE 5-6: SAFETY OVERRIDE + TRIP
    # ═══════════════════════════════════════════════════════════════
    v.append(f"    // ================================================================")
    v.append(f"    //  STAGE 5-6: SEVERITY, RISK, SAFETY OVERRIDE, TRIP")
    v.append(f"    // ================================================================")
    v.append(f"    wire override_temp      = (temp_x10 > 16'd600);")
    v.append(f"    wire override_overvolt  = (feat_cell_max > 16'd4350);")
    v.append(f"    wire override_undervolt = (feat_cell_min < 16'd2700);")
    v.append(f"    wire override_overcurr  = (current_x100 > 16'd3000);")
    v.append(f"    wire any_override = override_temp | override_overvolt | override_undervolt | override_overcurr;")
    v.append(f"")
    v.append(f"    wire [15:0] computed_risk = any_override ? 16'd10000 :")
    v.append(f"                               (winner_conf > 16'd10000) ? 16'd10000 : winner_conf;")
    v.append(f"")
    
    # ═══════════════════════════════════════════════════════════════
    # REGISTERED OUTPUT
    # ═══════════════════════════════════════════════════════════════
    v.append(f"    // ================================================================")
    v.append(f"    //  REGISTERED OUTPUT")
    v.append(f"    // ================================================================")
    v.append(f"    always @(posedge clk or negedge rst_n) begin")
    v.append(f"        if (!rst_n) begin")
    v.append(f"            fault_code <= 4'd0; risk_x100 <= 16'd0; trip_signal <= 1'b0;")
    v.append(f"            severity_x100 <= 16'd0; confidence_x100 <= 16'd10000;")
    v.append(f"            risk_level <= 3'd0; safety_override <= 1'b0;")
    v.append(f"            delta_v_x1000 <= 16'd0; cell_max_x1000 <= 16'd0; cell_min_x1000 <= 16'd0;")
    v.append(f"        end else if (seq_done) begin")
    v.append(f"            fault_code      <= any_override ? (override_temp ? 4'd5 : override_overvolt ? 4'd3 : override_undervolt ? 4'd4 : 4'd6) : winner_class;")
    v.append(f"            risk_x100       <= computed_risk;")
    v.append(f"            trip_signal     <= any_override | (computed_risk > 16'd8500);")
    v.append(f"            severity_x100   <= computed_risk;")
    v.append(f"            confidence_x100 <= winner_conf;")
    v.append(f"            risk_level      <= (computed_risk >= 16'd8500) ? 3'd3 : (computed_risk >= 16'd6500) ? 3'd2 : (computed_risk >= 16'd3500) ? 3'd1 : 3'd0;")
    v.append(f"            safety_override <= any_override;")
    v.append(f"            delta_v_x1000   <= feat_delta_v;")
    v.append(f"            cell_max_x1000  <= feat_cell_max;")
    v.append(f"            cell_min_x1000  <= feat_cell_min;")
    v.append(f"        end")
    v.append(f"    end")
    v.append(f"")
    v.append(f"endmodule")
    
    return "\n".join(v)


def main():
    print("=" * 70)
    print("  XGBoost-to-Verilog HYBRID Compiler (v2)")
    print("  FULL 720-TREE MODEL — Parallel + Sequential BRAM")
    print("  Team ANS_4X | PSGiTech | Caterpillar Tech Challenge 2026")
    print("=" * 70)

    print(f"\nLoading model: {MODEL_PATH}")
    trees, base_scores = load_model()
    print(f"  Total trees in model: {len(trees)}")
    print(f"  Classes: {NUM_CLASSES}")
    print(f"  Boosting rounds: {len(trees) // NUM_CLASSES}")
    print(f"  Base scores: {[f'{s:.4f}' for s in base_scores]}")

    print(f"\nCompiling HYBRID architecture:")
    print(f"  Parallel: {NUM_ROUNDS_PARALLEL} rounds ({NUM_TREES_PARALLEL} trees) in LUTs")
    print(f"  Sequential: {NUM_ROUNDS_SEQUENTIAL} rounds ({NUM_TREES_SEQUENTIAL} trees) in BRAM")

    # Backup existing file
    if os.path.exists(OUTPUT_PATH):
        backup = OUTPUT_PATH + ".v1_backup"
        if not os.path.exists(backup):
            shutil.copy2(OUTPUT_PATH, backup)
            print(f"\n  Backed up existing Verilog to: {os.path.basename(backup)}")

    verilog = generate_verilog(trees, base_scores)

    print(f"\nWriting Verilog: {OUTPUT_PATH}")
    os.makedirs(os.path.dirname(OUTPUT_PATH), exist_ok=True)
    with open(OUTPUT_PATH, "w", encoding="utf-8") as f:
        f.write(verilog)

    lines = verilog.count("\n") + 1
    size_kb = len(verilog) / 1024
    print(f"  Generated {lines} lines of Verilog ({size_kb:.1f} KB)")
    print(f"\n{'=' * 70}")
    print(f"  SUCCESS! Full 720-tree hybrid model compiled!")
    print(f"  Load {os.path.basename(OUTPUT_PATH)} into Vivado and re-synthesize.")
    print(f"{'=' * 70}")


if __name__ == "__main__":
    main()
