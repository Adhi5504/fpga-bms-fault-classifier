`timescale 1ns / 1ps
// ============================================================================
//  AXI4-Lite Wrapper for bms_hardware_ai (720-tree XGBoost engine)
//
//  Drop-in replacement for intelligent_bms_hls_0 in the block design.
//  Same AXI address map (0x10-0x68 inputs, 0x70/0x80/0x90 outputs, 0x00 ctrl).
//  Data format difference: inputs are 16-bit fixed-point packed into 32-bit
//  register words (Python pre-scales), NOT IEEE-754 floats.
//
//  Team ANS_4X | PSGiTech | Caterpillar Tech Challenge 2026
// ============================================================================

module bms_xgboost_axi #(
    parameter C_S_AXI_DATA_WIDTH = 32,
    parameter C_S_AXI_ADDR_WIDTH = 8    // 256 bytes, covers 0x00-0x94
)(
    // AXI4-Lite Slave Interface
    input  wire                              s_axi_aclk,
    input  wire                              s_axi_aresetn,

    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     s_axi_awaddr,
    input  wire [2:0]                        s_axi_awprot,
    input  wire                              s_axi_awvalid,
    output wire                              s_axi_awready,

    input  wire [C_S_AXI_DATA_WIDTH-1:0]     s_axi_wdata,
    input  wire [C_S_AXI_DATA_WIDTH/8-1:0]   s_axi_wstrb,
    input  wire                              s_axi_wvalid,
    output wire                              s_axi_wready,

    output wire [1:0]                        s_axi_bresp,
    output wire                              s_axi_bvalid,
    input  wire                              s_axi_bready,

    input  wire [C_S_AXI_ADDR_WIDTH-1:0]     s_axi_araddr,
    input  wire [2:0]                        s_axi_arprot,
    input  wire                              s_axi_arvalid,
    output wire                              s_axi_arready,

    output wire [C_S_AXI_DATA_WIDTH-1:0]     s_axi_rdata,
    output wire [1:0]                        s_axi_rresp,
    output wire                              s_axi_rvalid,
    input  wire                              s_axi_rready
);

    // ================================================================
    //  AXI4-Lite write channel state machine
    // ================================================================
    reg                              axi_awready_r;
    reg                              axi_wready_r;
    reg [1:0]                        axi_bresp_r;
    reg                              axi_bvalid_r;
    reg [C_S_AXI_ADDR_WIDTH-1:0]     axi_awaddr_r;

    reg                              axi_arready_r;
    reg [C_S_AXI_DATA_WIDTH-1:0]     axi_rdata_r;
    reg [1:0]                        axi_rresp_r;
    reg                              axi_rvalid_r;
    reg [C_S_AXI_ADDR_WIDTH-1:0]     axi_araddr_r;

    assign s_axi_awready = axi_awready_r;
    assign s_axi_wready  = axi_wready_r;
    assign s_axi_bresp   = axi_bresp_r;
    assign s_axi_bvalid  = axi_bvalid_r;
    assign s_axi_arready = axi_arready_r;
    assign s_axi_rdata   = axi_rdata_r;
    assign s_axi_rresp   = axi_rresp_r;
    assign s_axi_rvalid  = axi_rvalid_r;

    // ================================================================
    //  Register file — same addresses as HLS IP
    // ================================================================
    //  0x00: ap_ctrl   (bit0=ap_start W, bit1=ap_done R, bit2=ap_idle R)
    //  0x10: voltage   (16-bit fixed-point, zero-extended to 32)
    //  0x18: current
    //  0x20: temperature
    //  0x28: soc
    //  0x30: cell_v0   (= cell_v1 in 1-indexed convention)
    //  0x38: cell_v1   (= cell_v2)
    //  ...
    //  0x68: cell_v7   (= cell_v8)
    //  0x70: fault_code (read-only, 4-bit)
    //  0x80: trip_signal (read-only, 1-bit)
    //  0x90: risk_score (read-only, 16-bit fixed-point risk_x100)
    // ================================================================

    reg [15:0] reg_voltage;      // 0x10
    reg [15:0] reg_current;      // 0x18
    reg [15:0] reg_temperature;  // 0x20
    reg [15:0] reg_soc;          // 0x28
    reg [15:0] reg_cell_v [0:7]; // 0x30, 0x38, ..., 0x68

    // ap_start triggers a reset pulse to the engine
    reg        ap_start_r;
    reg        engine_rst_n;     // active-low reset to bms_hardware_ai
    reg [3:0]  rst_count;        // counts the reset pulse width

    // ================================================================
    //  Engine instantiation
    // ================================================================
    wire [15:0] out_risk_x100;
    wire [3:0]  out_fault_code;
    wire        out_trip_signal;
    wire [15:0] out_severity_x100;
    wire [15:0] out_confidence_x100;
    wire [2:0]  out_risk_level;
    wire        out_safety_override;
    wire [15:0] out_delta_v_x1000;
    wire [15:0] out_cell_max_x1000;
    wire [15:0] out_cell_min_x1000;
    wire        out_seq_done;

    bms_hardware_ai engine (
        .clk             (s_axi_aclk),
        .rst_n           (engine_rst_n),

        .voltage_x100    (reg_voltage),
        .current_x100    (reg_current),
        .temp_x10        (reg_temperature),
        .soc_x100        (reg_soc),
        .cell_v1_x1000   (reg_cell_v[0]),
        .cell_v2_x1000   (reg_cell_v[1]),
        .cell_v3_x1000   (reg_cell_v[2]),
        .cell_v4_x1000   (reg_cell_v[3]),
        .cell_v5_x1000   (reg_cell_v[4]),
        .cell_v6_x1000   (reg_cell_v[5]),
        .cell_v7_x1000   (reg_cell_v[6]),
        .cell_v8_x1000   (reg_cell_v[7]),

        .risk_x100       (out_risk_x100),
        .fault_code      (out_fault_code),
        .trip_signal     (out_trip_signal),
        .severity_x100   (out_severity_x100),
        .confidence_x100 (out_confidence_x100),
        .risk_level      (out_risk_level),
        .safety_override (out_safety_override),
        .delta_v_x1000   (out_delta_v_x1000),
        .cell_max_x1000  (out_cell_max_x1000),
        .cell_min_x1000  (out_cell_min_x1000),
        .seq_done        (out_seq_done)
    );

    // ================================================================
    //  ap_start → reset pulse logic
    //
    //  When the host writes bit0=1 to offset 0x00, we pulse engine_rst_n
    //  low for 8 clock cycles. This restarts the sequential BRAM engine
    //  from tree 0. When seq_done goes high, ap_done reads as 1.
    // ================================================================
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            engine_rst_n <= 1'b0;   // hold engine in reset until AXI bus is up
            rst_count    <= 4'd0;
            ap_start_r   <= 1'b0;
        end else if (ap_start_r) begin
            // Generate a reset pulse
            if (rst_count < 4'd8) begin
                engine_rst_n <= 1'b0;
                rst_count    <= rst_count + 4'd1;
            end else begin
                engine_rst_n <= 1'b1;
                ap_start_r   <= 1'b0;
            end
        end else begin
            engine_rst_n <= 1'b1;   // normal operation
        end
    end

    // ================================================================
    //  AXI WRITE: address phase
    // ================================================================
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            axi_awready_r <= 1'b0;
            axi_awaddr_r  <= {C_S_AXI_ADDR_WIDTH{1'b0}};
        end else if (~axi_awready_r && s_axi_awvalid && s_axi_wvalid) begin
            axi_awready_r <= 1'b1;
            axi_awaddr_r  <= s_axi_awaddr;
        end else begin
            axi_awready_r <= 1'b0;
        end
    end

    // AXI WRITE: data phase
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn)
            axi_wready_r <= 1'b0;
        else if (~axi_wready_r && s_axi_wvalid && s_axi_awvalid)
            axi_wready_r <= 1'b1;
        else
            axi_wready_r <= 1'b0;
    end

    // AXI WRITE: register update
    integer i;
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            reg_voltage     <= 16'd0;
            reg_current     <= 16'd0;
            reg_temperature <= 16'd0;
            reg_soc         <= 16'd0;
            for (i = 0; i < 8; i = i + 1)
                reg_cell_v[i] <= 16'd0;
        end else if (axi_awready_r && s_axi_awvalid && axi_wready_r && s_axi_wvalid) begin
            case (axi_awaddr_r[7:0])
                8'h00: begin
                    // ap_ctrl: bit0 = ap_start
                    if (s_axi_wdata[0]) begin
                        ap_start_r <= 1'b1;
                        rst_count  <= 4'd0;
                    end
                end
                8'h10: reg_voltage          <= s_axi_wdata[15:0];
                8'h18: reg_current          <= s_axi_wdata[15:0];
                8'h20: reg_temperature      <= s_axi_wdata[15:0];
                8'h28: reg_soc              <= s_axi_wdata[15:0];
                8'h30: reg_cell_v[0]        <= s_axi_wdata[15:0];
                8'h38: reg_cell_v[1]        <= s_axi_wdata[15:0];
                8'h40: reg_cell_v[2]        <= s_axi_wdata[15:0];
                8'h48: reg_cell_v[3]        <= s_axi_wdata[15:0];
                8'h50: reg_cell_v[4]        <= s_axi_wdata[15:0];
                8'h58: reg_cell_v[5]        <= s_axi_wdata[15:0];
                8'h60: reg_cell_v[6]        <= s_axi_wdata[15:0];
                8'h68: reg_cell_v[7]        <= s_axi_wdata[15:0];
                default: ; // ignore writes to other addresses
            endcase
        end
    end

    // AXI WRITE: response
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            axi_bvalid_r <= 1'b0;
            axi_bresp_r  <= 2'b00;
        end else if (axi_awready_r && s_axi_awvalid && axi_wready_r && s_axi_wvalid && ~axi_bvalid_r) begin
            axi_bvalid_r <= 1'b1;
            axi_bresp_r  <= 2'b00;   // OKAY
        end else if (s_axi_bready && axi_bvalid_r) begin
            axi_bvalid_r <= 1'b0;
        end
    end

    // ================================================================
    //  AXI READ: address phase
    // ================================================================
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            axi_arready_r <= 1'b0;
            axi_araddr_r  <= {C_S_AXI_ADDR_WIDTH{1'b0}};
        end else if (~axi_arready_r && s_axi_arvalid) begin
            axi_arready_r <= 1'b1;
            axi_araddr_r  <= s_axi_araddr;
        end else begin
            axi_arready_r <= 1'b0;
        end
    end

    // AXI READ: data phase
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            axi_rvalid_r <= 1'b0;
            axi_rresp_r  <= 2'b00;
        end else if (axi_arready_r && s_axi_arvalid && ~axi_rvalid_r) begin
            axi_rvalid_r <= 1'b1;
            axi_rresp_r  <= 2'b00;   // OKAY
        end else if (axi_rvalid_r && s_axi_rready) begin
            axi_rvalid_r <= 1'b0;
        end
    end

    // AXI READ: register mux
    always @(posedge s_axi_aclk) begin
        if (!s_axi_aresetn) begin
            axi_rdata_r <= 32'd0;
        end else if (axi_arready_r && s_axi_arvalid && ~axi_rvalid_r) begin
            case (axi_araddr_r[7:0])
                // 0x00: ap_ctrl — bit0=ap_start(always reads 0), bit1=ap_done, bit2=ap_idle
                8'h00: axi_rdata_r <= {29'd0, out_seq_done, out_seq_done, 1'b0};
                //                             bit2=idle     bit1=done     bit0=start

                // Input registers (read back what was written)
                8'h10: axi_rdata_r <= {16'd0, reg_voltage};
                8'h18: axi_rdata_r <= {16'd0, reg_current};
                8'h20: axi_rdata_r <= {16'd0, reg_temperature};
                8'h28: axi_rdata_r <= {16'd0, reg_soc};
                8'h30: axi_rdata_r <= {16'd0, reg_cell_v[0]};
                8'h38: axi_rdata_r <= {16'd0, reg_cell_v[1]};
                8'h40: axi_rdata_r <= {16'd0, reg_cell_v[2]};
                8'h48: axi_rdata_r <= {16'd0, reg_cell_v[3]};
                8'h50: axi_rdata_r <= {16'd0, reg_cell_v[4]};
                8'h58: axi_rdata_r <= {16'd0, reg_cell_v[5]};
                8'h60: axi_rdata_r <= {16'd0, reg_cell_v[6]};
                8'h68: axi_rdata_r <= {16'd0, reg_cell_v[7]};

                // Output registers (from the engine)
                8'h70: axi_rdata_r <= {28'd0, out_fault_code};
                8'h74: axi_rdata_r <= {31'd0, out_seq_done};     // fault_code_ap_vld
                8'h80: axi_rdata_r <= {31'd0, out_trip_signal};
                8'h84: axi_rdata_r <= {31'd0, out_seq_done};     // trip_signal_ap_vld
                8'h90: axi_rdata_r <= {16'd0, out_risk_x100};    // risk as fixed-point u16
                8'h94: axi_rdata_r <= {31'd0, out_seq_done};     // risk_score_ap_vld

                default: axi_rdata_r <= 32'd0;
            endcase
        end
    end

endmodule
