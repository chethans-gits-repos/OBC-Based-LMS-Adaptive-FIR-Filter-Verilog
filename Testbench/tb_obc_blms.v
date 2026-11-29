// ============================================================================
// Project : OBC-Based LMS Adaptive FIR Filter using Verilog HDL
// Name    : Chetan Kumar Kenche
// College : IIT Guwahati
// Date    : 29 November 2026
// File    : tb_obc_blms.v
// Purpose : Fixed-input functional testbench with a final residual-error threshold check.
// ============================================================================

`timescale 1ns / 1ps
// tb_obc_blms.v - Fixed-input simulation with final error check
module tb_obc_blms;

localparam W     = 8;
localparam ACC_W = 32;

reg clk;
reg rst_n;
reg start;

// Test inputs
reg signed [W-1:0] x0, x1, x2, x3;
reg signed [W-1:0] d_in;

// Test outputs
wire                    busy, done;
wire signed [ACC_W-1:0] top_out;
wire signed [W-1:0]     error_val;
wire signed [W-1:0]     w0_out, w1_out, w2_out, w3_out;

integer iter;

// Top Module Instantiation
OBC_BLMS_TOP #(.W(W), .ACC_W(ACC_W)) u_top (
.clk       (clk),
.rst_n     (rst_n),
.start     (start),
.x0        (x0),
.x1        (x1),
.x2        (x2),
.x3        (x3),
.d_in      (d_in),
.out_data (top_out),
.busy      (busy),
.done      (done),
.error_val (error_val),
.w0_out    (w0_out),
.w1_out    (w1_out),
.w2_out    (w2_out),
.w3_out    (w3_out)
);

// 100 MHz Clock Generation
// The #5 half-period with 1 ns timescale creates a 10 ns (100 MHz) simulation clock.
initial begin
clk = 0;
forever #5 clk = ~clk;
end

// Test Sequence
// Apply reset, then hold the input vector and desired response constant for all trials.
initial begin
rst_n = 0;
start = 0;
x0 = 0; x1 = 0; x2 = 0; x3 = 0; d_in = 0;

#20;
rst_n = 1;

// Feed Sample Data
x0 = 8'sd2; x1 = 8'sd4; x2 = 8'sd6; x3 = 8'sd8;
d_in = 8'sd15; // Desired target

$display("Starting OBC-BLMS Adaptation...");

// One start pulse requests one complete LMS transaction. Posedge driving can race the DUT in some simulators.
for (iter = 1; iter <= 20; iter = iter + 1) begin
@(posedge clk);
start = 1;
@(posedge clk);
start = 0;

// Wait for FSM completion
// Wait for the controller to report completion before the next transaction.
wait(done);
@(posedge clk);
// Original display prints only w0, even though the label mentions all four weights.
$display("Iter %2d | Error: %3d | Weights (w0..w3): %3d", iter, error_val, w0_out);
end

#20;
$display("Simulation Complete. Final Error: %d, Updated Weight 0: %d", error_val, w0_out);

// The original check evaluates only final error; it is not a full per-cycle scoreboard.
if (error_val == 0)
$display("PASS: Filter converged to zero error.");
else if (error_val > -5 && error_val < 5)
$display("PASS: Filter converged within threshold.");
else
$display("FAIL: Filter did not converge.");

$finish;
end

endmodule
