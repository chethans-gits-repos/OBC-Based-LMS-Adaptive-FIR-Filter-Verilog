// ============================================================================
// Project : OBC-Based LMS Adaptive FIR Filter using Verilog HDL
// Name    : Chetan Kumar Kenche
// College : IIT Guwahati
// Date    : 29 November 2026
// File    : ECU.v
// Purpose : Clocked error register: desired response minus completed FIR output.
// ============================================================================

`timescale 1ns / 1ps
// ECU.v - Registered Error Computation Unit
module ECU #(
parameter W      = 8,
parameter ACC_W = 32
)(
input wire                     clk,
input wire                     rst_n,
input wire                     ctr5, // 0 = Register error, 1 = Hold
input wire signed [W-1:0]      d_in,
input wire signed [ACC_W-1:0] y_in,
output reg signed [W-1:0]      e_out
);

// On reset clear the error. When ctr5 is low, capture the error on the rising clock edge.
always @(posedge clk or negedge rst_n) begin
if (!rst_n) begin
e_out <= {W{1'b0}};
end else if (!ctr5) begin

// and compute the error signal e = d - y
// Only the low W bits of y_in are used. The W-bit result wraps rather than saturating.
e_out <= d_in - y_in[W-1:0];
end
end

endmodule
