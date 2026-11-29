// ============================================================================
// Project : OBC-Based LMS Adaptive FIR Filter using Verilog HDL
// Name    : Chetan Kumar Kenche
// College : IIT Guwahati
// Date    : 29 November 2026
// File    : CU.v
// Purpose : Seven-state controller for the sample-by-sample OBC-LMS filter.
// ============================================================================

`timescale 1ns / 1ps
// CU.v - Multi-cycle FSM for OBC-LMS
module CU #(
parameter L = 4,
parameter W = 8
)(
input wire        clk,
input wire        rst_n,
input wire        start,

// Control signals matching the OBC architecture
output reg        ctr1,    // 0 = Write LUT, 1 = Read/Hold Mode
output reg        ctr2,    // 1 = Weight Address (Filter), 0 = Error Address (Weight Inc)
output reg        ctr3,    // 1 = Subtract MSB sign bit (l == W-1), 0 = Add bit (l < W-1)
output reg        ctr4,    // 1 = Preload/Reset Accumulator at l == 0, 0 = Shift-Accumulate
output reg        ctr5,    // 0 = Register error (ERR_COMP), 1 = Hold
output reg        E_RW,    // 0 = Write/Hold, 1 = Read Enable (active only in FILTER & WEIGHT_INC)
output reg        wuu_en, // Enable Weight Update Unit
output wire [2:0] bit_idx, // Dynamic bit-slice index (0 to W-1)

output reg        busy,
output reg        done
);

// State encodings. With L=4 and W=8, the processing schedule is 4+8+1+8+1 clocks.
localparam IDLE       = 3'd0;
localparam LUT_UPDATE = 3'd1;
localparam FILTER     = 3'd2;
localparam ERR_COMP   = 3'd3;
localparam WEIGHT_INC = 3'd4;
localparam WEIGHT_UPD = 3'd5;
localparam DONE_ST    = 3'd6;

reg [2:0] state, next_state;
reg [3:0] counter, next_counter;

// Expose the LSB-to-MSB bit counter to DA_UNIT
assign bit_idx = counter[2:0];

// Sequential state/counter registers; reset is asynchronous and active low.
always @(posedge clk or negedge rst_n) begin
if (!rst_n) begin
state   <= IDLE;
counter <= 4'd0;
end else begin
state   <= next_state;
counter <= next_counter;
end
end

// Combinational next-state logic and default controls prevent accidental writes.
always @(*) begin
// Default assignments: Hold mode (ctr1=1, E_RW=0 prevents unintended shifts)
next_state    = state;
next_counter = counter;
busy          = 1'b1;
done          = 1'b0;
wuu_en        = 1'b0;
ctr1         = 1'b1;
ctr2         = 1'b1;
ctr3         = 1'b0;
ctr4         = 1'b0;
ctr5         = 1'b1;
E_RW         = 1'b0;

case (state)
// Accept a transaction only in IDLE. External input samples must stay stable until completion.
IDLE: begin
busy = 1'b0;
if (start) begin
next_state   = LUT_UPDATE;
next_counter = 4'd0;
end
end

// All four LUT entries are written in parallel on every one of these four clocks.
LUT_UPDATE: begin
ctr1 = 1'b0;
E_RW = 1'b0; // Write mode (!E_RW && !ctr1)
if (counter == (1 << (L-2)) - 1) begin
next_state   = FILTER;
next_counter = 4'd0;
end else begin
next_counter = counter + 1'b1;
end
end

// Scan weight bit slices from LSB to sign bit; preload offset on the first cycle.
FILTER: begin
ctr1 = 1'b1;
ctr2 = 1'b1;                // Select weight bit-slices
E_RW = 1'b1;                // Read & Shift-Accumulate mode (E_RW && ctr1)
ctr4 = (counter == 4'd0); // Preload offset at l == 0
ctr3 = (counter == W - 1); // Subtract sign bit at l == W-1
if (counter == W - 1) begin
next_state   = ERR_COMP;
next_counter = 4'd0;
end else begin
next_counter = counter + 1'b1;
end
end

// Register the desired-minus-filter-output error on the next rising edge.
ERR_COMP: begin
ctr5        = 1'b0; // Pulse low to register error in ECU
next_state = WEIGHT_INC;
end

// Auxiliary DA pass on repeated scalar error bits; its result is not consumed by WUU.
WEIGHT_INC: begin
ctr1 = 1'b1;
ctr2 = 1'b0;                // Select error bit-slices
E_RW = 1'b1;                // Read & Shift-Accumulate mode (E_RW && ctr1)
ctr4 = (counter == 4'd0); // Reset acc with offset at l == 0
ctr3 = (counter == W - 1); // Subtract sign bit at l == W-1
if (counter == W - 1) begin
next_state   = WEIGHT_UPD;
next_counter = 4'd0;
end else begin
next_counter = counter + 1'b1;
end
end

// Enable all four independent coefficient updates on one rising edge.
WEIGHT_UPD: begin
ctr5       = 1'b1; // Hold registered error
wuu_en     = 1'b1; // Trigger WUU weight update
next_state = DONE_ST;
end

// done is asserted for this state; the shared accumulator now holds the auxiliary result.
DONE_ST: begin
busy       = 1'b0;
done       = 1'b1;
next_state = IDLE;
end

default: next_state = IDLE;
endcase
end

endmodule
