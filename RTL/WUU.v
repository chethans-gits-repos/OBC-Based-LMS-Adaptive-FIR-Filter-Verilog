// ============================================================================
// Project : OBC-Based LMS Adaptive FIR Filter using Verilog HDL
// Name    : Chetan Kumar Kenche
// College : IIT Guwahati
// Date    : 29 November 2026
// File    : WUU.v
// Purpose : One LMS tap update; four instances operate in parallel in the top module.
// ============================================================================

`timescale 1ns / 1ps
// WUU.v - Weight Updating Unit
module WUU #(
parameter W        = 8,
parameter MU_SHIFT = 2
)(
input wire                 clk,
input wire                 rst_n,
input wire                 wuu_en,

input   wire signed [W-1:0] w_in,
input   wire signed [W-1:0] x_in, // Input sample for this tap
input   wire signed [W-1:0] error, // Shared scalar error from the filter

output reg     signed [W-1:0] w_out
);

// Calculate the independent gradient for this specific tap (x_in * error)
// The product of two W-bit numbers requires 2*W bits to prevent overflow
// Full signed product of the tap sample and the shared error.
wire signed [(2*W)-1:0] gradient        = x_in * error;

// Scale the weight increment term by step-size mu (arithmetic right shift)
// The top overrides MU_SHIFT to 5; signed shifts round toward negative infinity.
wire signed [(2*W)-1:0] gradient_scaled = gradient >>> MU_SHIFT;

// The stored coefficient changes only when wuu_en is asserted.
always @(posedge clk or negedge rst_n) begin
if (!rst_n) begin
w_out <= {W{1'b0}};
end else if (wuu_en) begin
// Update the weights: w_new = w_old + (gradient >>> MU_SHIFT)
// Truncate the scaled gradient back to W bits to match weight width
// The update is truncated to W bits and added modulo 2**W (no saturation).
w_out <= w_in + gradient_scaled[W-1:0];
end
end

endmodule
