// ============================================================================
// Project : OBC-Based LMS Adaptive FIR Filter using Verilog HDL
// Name    : Chetan Kumar Kenche
// College : IIT Guwahati
// Date    : 29 November 2026
// File    : OBC_BLMS_TOP.v
// Purpose : Top-level wiring for the sample-by-sample LMS implementation; legacy module name retained.
// ============================================================================

`timescale 1ns / 1ps
// OBC_BLMS_TOP.v - Complete closed-loop adaptive filter
module OBC_BLMS_TOP #(
parameter W      = 8,
parameter ACC_W = 32
)(
input wire                     clk,
input wire                     rst_n,
input wire                     start,
input wire signed [W-1:0]      x0, x1, x2, x3,
input wire signed [W-1:0]      d_in,

output wire signed [ACC_W-1:0] out_data,
output wire                    busy,
output wire                    done,
output wire signed [W-1:0]    error_val,
output wire signed [W-1:0]    w0_out, w1_out, w2_out, w3_out
);

// Internal FSM Control Wires
wire ctr1, ctr2, ctr3, ctr4, ctr5, E_RW, wuu_en;
wire [2:0] bit_idx;

// Internal Feedback Wires (Error)
wire signed [W-1:0] e0, e1, e2, e3;

// Internal Feedback Wires (Weights)
wire signed [W-1:0] w0_int, w1_int, w2_int, w3_int;

// CU coordinates the table loading, FIR calculation, error capture and adaptation.
// 1. Control Unit Instantiation
CU #(
.L(4), .W(W)
) control_unit (
.clk     (clk),
.rst_n   (rst_n),
.start   (start),
.ctr1    (ctr1),
.ctr2    (ctr2),
.ctr3    (ctr3),
.ctr4    (ctr4),
.ctr5    (ctr5),
.E_RW    (E_RW),
.wuu_en (wuu_en),
.bit_idx (bit_idx),
.busy    (busy),
.done    (done)
);

// 2. DA Datapath Instantiation
// DA output is shared between the FIR pass and the auxiliary error-address pass.
DA_UNIT #(
.W(W), .ACC_W(ACC_W)
) datapath (
.clk         (clk),
.rst_n       (rst_n),
.ctr1        (ctr1),
.ctr2        (ctr2),
.ctr3        (ctr3),
.ctr4        (ctr4),
.E_RW        (E_RW),
.bit_idx     (bit_idx),
.x0          (x0),
.x1          (x1),
.x2          (x2),
.x3          (x3),
.w0          (w0_int),
.w1          (w1_int),
.w2          (w2_int),
.w3          (w3_int),
.e0          (e0),
.e1          (e1),
.e2          (e2),
.e3          (e3),
.accumulator (out_data)
);

// 3. Error Computation Unit Instantiation (Registered on !ctr5)
// ECU samples the completed FIR result before the auxiliary DA pass overwrites it.
ECU #(
.W(W), .ACC_W(ACC_W)
) u_ecu (
.clk   (clk),
.rst_n (rst_n),
.ctr5 (ctr5),
.d_in (d_in),
.y_in (out_data),
.e_out (e0)
);

// Broadcast the registered scalar error to DA datapath and testbench
// All four error inputs are copies of one scalar error, not a block of independent errors.
assign e1        = e0;
assign e2        = e0;
assign e3        = e0;
assign error_val = e0;

// 4. Weight Updating Units Instantiation
// Use individual x_in taps and shared error; auxiliary DA output is unused
// Each tap multiplies its own input by the shared error. No auxiliary DA result is used.
WUU #(.W(W), .MU_SHIFT(5)) u_wuu0 (
.clk    (clk),
.rst_n (rst_n),
.wuu_en (wuu_en),
.w_in   (w0_int),
.x_in   (x0),
.error (e0),
.w_out (w0_int)
);

WUU #(.W(W), .MU_SHIFT(5)) u_wuu1 (
.clk    (clk),
.rst_n (rst_n),
.wuu_en (wuu_en),
.w_in   (w1_int),
.x_in   (x1),
.error (e0),
.w_out (w1_int)
);

WUU #(.W(W), .MU_SHIFT(5)) u_wuu2 (
.clk    (clk),
.rst_n (rst_n),
.wuu_en (wuu_en),
.w_in   (w2_int),
.x_in   (x2),
.error (e0),
.w_out (w2_int)
);

WUU #(.W(W), .MU_SHIFT(5)) u_wuu3 (
.clk    (clk),
.rst_n (rst_n),
.wuu_en (wuu_en),
.w_in   (w3_int),
.x_in   (x3),
.error (e0),
.w_out (w3_int)
);

// Assign internal weights to top-level outputs
// Expose stored weight codes directly for simulation and observation.
assign w0_out = w0_int;
assign w1_out = w1_int;
assign w2_out = w2_int;
assign w3_out = w3_int;

endmodule
