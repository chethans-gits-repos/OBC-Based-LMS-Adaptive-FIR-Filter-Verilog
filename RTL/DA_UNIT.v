// ============================================================================
// Project : OBC-Based LMS Adaptive FIR Filter using Verilog HDL
// Name    : Chetan Kumar Kenche
// College : IIT Guwahati
// Date    : 29 November 2026
// File    : DA_UNIT.v
// Purpose : Four-entry non-recursive OBC distributed-arithmetic datapath.
// ============================================================================

`timescale 1ns / 1ps
// DA_UNIT.v - Shift-accumulate with compact non-recursive OBC LUT
module DA_UNIT #(
parameter W      = 8,
parameter ACC_W = 32
)(
input wire                     clk,
input wire                     rst_n,

// Control from CU
input wire                           ctr1,    // 0 = Write LUT, 1 = Read Mode
input wire                           ctr2,    // 1 = Weight Address (Filter), 0 = Error Address (Weight Inc)
input wire                           ctr3,    // 1 = Subtract MSB sign bit (l == W-1), 0 = Add
input wire                           ctr4,    // 1 = Preload offset at l == 0, 0 = Accumulate
input wire                           E_RW,    // 0 = Write/Hold, 1 = Read Enable
input wire [2:0]                     bit_idx, // Dynamic bit index (0 = LSB to W-1 = MSB)

// Data Inputs
input wire signed [W-1:0]            x0, x1, x2, x3,
input wire signed [W-1:0]            w0, w1, w2, w3, // Weights
input wire signed [W-1:0]            e0, e1, e2, e3, // Errors

// Output (Scaled Integer Result)
output wire signed [ACC_W-1:0] accumulator
);

// 4-word LUT memory for compact OBC (L=4 -> 2^(L-2) = 4 words)
// Each entry is a signed combination of x1, x2 and x3; x0 is added separately.
reg signed [ACC_W-1:0] lut_mem [0:3];
reg signed [ACC_W-1:0] acc_raw;

// Sign-extend inputs to ACC_W bits
// Extend before adding/subtracting so signed 8-bit inputs do not overflow narrow sums.
wire signed [ACC_W-1:0] x0_ext = {{(ACC_W-W){x0[W-1]}}, x0};
wire signed [ACC_W-1:0] x1_ext = {{(ACC_W-W){x1[W-1]}}, x1};
wire signed [ACC_W-1:0] x2_ext = {{(ACC_W-W){x2[W-1]}}, x2};
wire signed [ACC_W-1:0] x3_ext = {{(ACC_W-W){x3[W-1]}}, x3};

// LUT contents: signed combinations of x1, x2 and x3
wire signed [ACC_W-1:0] obc_sum_0 = x1_ext + x2_ext + x3_ext; // Addr 00
wire signed [ACC_W-1:0] obc_sum_1 = x1_ext + x2_ext - x3_ext; // Addr 01
wire signed [ACC_W-1:0] obc_sum_2 = x1_ext - x2_ext + x3_ext; // Addr 10
wire signed [ACC_W-1:0] obc_sum_3 = x1_ext - x2_ext - x3_ext; // Addr 11

// 1. Dynamic Bit-Slice Selection (LSB to MSB via bit_idx)
// Complement the bit slices for OBC address/sign selection
// The controller selects one bit from each weight (or each repeated error) per cycle.
wire [3:0] raw_slice = ctr2 ? {w3[bit_idx], w2[bit_idx], w1[bit_idx], w0[bit_idx]}
: {e3[bit_idx], e2[bit_idx], e1[bit_idx], e0[bit_idx]};
wire [3:0] b_bar     = ~raw_slice;

// 2. OBC XOR addressing network
// Complement and XOR recoding select the stored combination and its sign.
wire       A0       = b_bar[0];      // Controls +/- x0_ext
wire       A1       = b_bar[1];      // Controls +/- lut_mem output
wire       a2       = b_bar[2] ^ A1; // LUT MSB address bit
wire       a3       = b_bar[3] ^ A1; // LUT LSB address bit
wire [1:0] obc_addr = {a2, a3};

// 3. Reconstruct Full 4-Tap OBC Term: 2 * G(A) = (+/- LUT[a2,a3]) + (+/- x0)
// Reconstruct the signed four-tap bipolar partial sum for this bit position.
wire signed [ACC_W-1:0] lut_val    = lut_mem[obc_addr];
wire signed [ACC_W-1:0] lut_signed = A1 ? -lut_val : lut_val;
wire signed [ACC_W-1:0] x0_signed = A0 ? -x0_ext : x0_ext;
wire signed [ACC_W-1:0] G_full_2x = lut_signed + x0_signed;

// 4. Initial OBC Offset Term at l == 0: -(x0 + x1 + x2 + x3)
// The initial negative sum cancels the constant term introduced by bipolar recoding.
wire signed [ACC_W-1:0] offset_2G0 = -(lut_mem[0] + x0_ext);

// 5. Add/Subtract Control via ctr3 (Subtract at MSB l == W-1, Add for l < W-1)
// The most-significant two's-complement bit has negative weight.
wire signed [ACC_W-1:0] sa_term    = ctr3 ? -G_full_2x : G_full_2x;

// LUT and accumulator are synchronous registers with active-low asynchronous reset.
always @(posedge clk or negedge rst_n) begin
if (!rst_n) begin
acc_raw     <= {ACC_W{1'b0}};
lut_mem[0] <= {ACC_W{1'b0}};
lut_mem[1] <= {ACC_W{1'b0}};
lut_mem[2] <= {ACC_W{1'b0}};
lut_mem[3] <= {ACC_W{1'b0}};
end else begin
if (!E_RW && !ctr1) begin
// LUT_UPDATE Phase: Load 4-word OBC combinations of (x1, x2, x3)
lut_mem[0] <= obc_sum_0;
lut_mem[1] <= obc_sum_1;
lut_mem[2] <= obc_sum_2;
lut_mem[3] <= obc_sum_3;
acc_raw     <= {ACC_W{1'b0}};
end else if (E_RW && ctr1) begin
// Read Phase (FILTER & WEIGHT_INC): Signed shift-accumulate
if (ctr4) begin
// Cycle l == 0: Preload initial offset + LSB contribution
// At bit zero, initialize with the OBC offset plus the first partial sum.
acc_raw <= offset_2G0 + sa_term;
end else begin
// Cycles l == 1 to W-1: Accumulate weighted bit-slice
// Weight each subsequent partial sum by 2**bit_idx, then add to the accumulator.
acc_raw <= acc_raw + (sa_term <<< bit_idx);
end
end
end
end

// Q4.3 Fixed-Point Normalization (divides 2 * sum(x_r * w_r) by 16 -> sum / 8)
// The accumulated value is twice the integer dot product; >>>4 gives floor(dot/8).
assign accumulator = acc_raw >>> 4;

endmodule
