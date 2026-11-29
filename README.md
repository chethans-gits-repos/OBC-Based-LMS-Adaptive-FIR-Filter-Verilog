# OBC-Based LMS Adaptive FIR Filter Using Verilog HDL

**Name:** Chetan Kumar Kenche  
**Institution:** IIT Guwahati  
**Date:** 29 November 2026  
**Course:** EE 5434 — VLSI Digital Signal Processing

## Overview

This educational RTL project implements a four-tap adaptive FIR filter using sample-by-sample least mean squares (LMS) adaptation and non-recursive Offset Binary Coding (OBC) based Distributed Arithmetic (DA). The FIR dot product is calculated with a compact four-entry lookup table, XOR address reconstruction, signed addition and shifting rather than explicit multiplication in the filtering datapath. Four parallel weight-update units use signed multiplication for LMS adaptation.

The active Verilog listings are reconstructed from the project report appendices. Only comments and formatting have been clarified; executable statements and original module names are retained.

## Key results

| Parameter | Result |
|---|---:|
| Number of taps | 4 |
| Input / weight / error width | 8 bits signed |
| Intermediate accumulator | 32 bits signed |
| Conventional DA / basic OBC / implemented table | 16 / 8 / 4 logical entries |
| Logical table-entry reduction vs conventional DA | 75% |
| Controller processing latency | 22 clock periods |
| Minimum accepted-start spacing | 24 clock periods |
| Testbench clock (simulation only) | 100 MHz |
| Test transactions | 20 |
| Initial / final error code | 15 / 3 |
| Final weight codes | [0, 2, 4, 8] |
| Final FIR output | 12 |
| Independent arithmetic reference check | 10,000 / 10,000 matches |

The error magnitude decreases by 80% for the supplied constant-input example. This is not a claim of zero-error convergence, general system identification, physical resource reduction, timing closure or measured FPGA power. The arithmetic test is an integer software reference check, not an HDL regression.

## Architecture

![Functional architecture reconstructed from the RTL](Results/Architecture.png)

```mermaid
flowchart LR
    X[Four input samples] --> DA[OBC DA datapath]
    W[Four weight registers] --> DA
    DA --> ECU[Error computation unit]
    D[Desired sample] --> ECU
    ECU --> WUU[Four LMS weight-update units]
    X --> WUU
    WUU --> W
    CU[Seven-state controller] -.-> DA
    CU -.-> ECU
    CU -.-> WUU
    ECU -. Auxiliary error-address pass .-> DA
```

The external inputs are four tap samples, not a built-in serial input delay line. They must remain stable during each transaction. The auxiliary DA pass shares the accumulator but does not feed the weight-update products.

## Mathematical model

The conventional adaptive FIR and LMS equations are

$$
y[n]=\sum_{i=0}^{3}w_i[n]x_i[n],\qquad e[n]=d[n]-y[n].
$$

$$
w_i[n+1]=w_i[n]+\mu e[n]x_i[n].
$$

### OBC lookup and signed accumulation

For each bit position $j$ of the signed eight-bit weight code $W_i$, define $b_{i,j}$ as its binary bit and $P_j=\sum_i(2b_{i,j}-1)x_i$. The four-entry table stores:

| Address | Value |
|---|---|
| 00 | x1 + x2 + x3 |
| 01 | x1 + x2 - x3 |
| 10 | x1 - x2 + x3 |
| 11 | x1 - x2 - x3 |

The complemented weight bits determine sign controls $A_0=\overline{b_0}$ and $A_1=\overline{b_1}$, and the two-bit address is $(\overline{b_2}\oplus A_1,\overline{b_3}\oplus A_1)$. Conditional negation of the LUT output and of $x_0$ reconstructs $P_j$. The accumulator implements

$$
A=-\sum_{i=0}^{3}x_i+\sum_{j=0}^{6}2^jP_j-2^7P_7=2\sum_{i=0}^{3}x_i W_i.
$$

The sign bit is subtracted rather than added. `acc_raw >>> 4` yields the normalized integer FIR output:

$$
y_{\mathrm{int}}=\left\lfloor\frac{\sum_i x_iW_i}{8}\right\rfloor.
$$

### Fixed-point LMS

The eight-bit signed coefficient code has three fractional bits (Q4.3 with the sign bit excluded from the integer-bit count). The real coefficient is $W_i/8$. Input, desired response and error are signed integer codes. The top-level WUU instances override `MU_SHIFT` to 5, giving

$$
W_i[n+1]=W_i[n]+\left\lfloor\frac{x_i[n]e[n]}{32}\right\rfloor
$$

with eight-bit wraparound. The effective step size for real-valued weights is 1/256 before quantization. The signed arithmetic right shift rounds toward negative infinity; no saturation is implemented.

## RTL modules

| Module | Function |
|---|---|
| [CU.v](RTL/CU.v) | Seven-state controller and bit-slice sequencing |
| [DA_UNIT.v](RTL/DA_UNIT.v) | OBC table, address recoding, sign reconstruction and accumulation |
| [ECU.v](RTL/ECU.v) | Registered desired-minus-FIR-output error |
| [WUU.v](RTL/WUU.v) | One signed gradient product and weight register |
| [OBC_BLMS_TOP.v](RTL/OBC_BLMS_TOP.v) | Top-level integration (legacy BLMS name retained) |
| [tb_obc_blms.v](Testbench/tb_obc_blms.v) | Constant-input test and final error threshold check |

## Controller schedule and latency

| State | Clock periods | Operation |
|---|---:|---|
| IDLE | Variable | Accept start |
| LUT_UPDATE | 4 | Rewrite all four entries in parallel on each clock |
| FILTER | 8 | Process eight weight bit slices |
| ERR_COMP | 1 | Register scalar error |
| WEIGHT_INC | 8 | Auxiliary DA pass using repeated error bits |
| WEIGHT_UPD | 1 | Update all four coefficients |
| DONE_ST | 1 | Assert done and return to IDLE |

The accepted-start-to-done interval is 22 clock periods (220 ns at the testbench's 100 MHz). The earliest accepted-start spacing is 24 clocks, corresponding to a theoretical controller initiation rate of about 4.17 million transactions/s at that simulated clock. These are cycle-derived figures, not measured hardware performance.

## Simulation results

### Full-run waveform

![Full-run simulation waveform from the project report](Results/Simulation_Waveform.png)

### Expanded waveform

![Expanded simulation waveform from the project report](Results/Expanded_Waveform.png)

### Error reduction and numerical reference

For the constant input vector `[2, 4, 6, 8]`, desired code `15` and zero initial weights:

| Iteration | FIR output | Error | Updated weight codes |
|---:|---:|---:|---|
| 1 | 0 | 15 | [0, 1, 2, 3] |
| 2 | 5 | 10 | [0, 2, 3, 5] |
| 3 | 8 | 7 | [0, 2, 4, 6] |
| 4 | 10 | 5 | [0, 2, 4, 7] |
| 5 | 11 | 4 | [0, 2, 4, 8] |
| 6–20 | 12 | 3 | [0, 2, 4, 8] |

![Independent integer reference model, not simulator waveform](Results/Error_Convergence.png)

The final real-valued coefficients are `[0, 0.25, 0.5, 1]`. The error remains at 3 because all four gradient increments shift to zero. The table and graph are independently computed integer-reference results, consistent with the supplied simulation screenshots. See [reference data](Results/Reference_Adaptation.csv).

### RTL schematic

![RTL schematic extracted from the report](Results/RTL_Schematic.png)

This is a supplied schematic from the course report, not a newly synthesized design.

## Running the simulation

Use a Verilog-capable simulator such as Xilinx Vivado or ISE/ISim. Add the five `RTL/*.v` files as design sources, add `Testbench/tb_obc_blms.v` as a simulation source, set `tb_obc_blms` as simulation top, and run behavioral simulation to completion. Inspect `error_val`, `w0_out` through `w3_out`, `start`, `busy` and `done`.

An alternative command for Icarus Verilog (requires it to be installed):

```sh
iverilog -g2005 -s tb_obc_blms -o sim.vvp RTL/*.v Testbench/tb_obc_blms.v
vvp sim.vvp
```

The original testbench drives `start` on the positive clock edge, so a simulator scheduling race is possible. These reconstructed sources have not been compiled or rerun for this repository preparation. The original testbench prints only `w0_out` despite its plural weight label.

## Scope and limitations

- This is sample-by-sample LMS, not block LMS, despite the legacy `OBC_BLMS_TOP` name.
- The FIR datapath has no explicit multiplier; the four WUU modules do. The entire system is not multiplierless.
- `out_data` is the shared accumulator output. The FIR result is valid for ECU capture after FILTER; the later auxiliary error-address pass overwrites it. Do not interpret `out_data` at `done` as the held FIR output.
- The fixed three-bit bit index and four-entry LUT are designed for the default four-tap, eight-bit configuration. Wider or different tap configurations require changes.
- Four repeated LUT writes and the unused eight-cycle auxiliary DA pass are potential future optimizations; they are preserved here.
- Error and coefficient truncation, signed-shift quantization, lack of saturation, and limited fixed-vector testing constrain verification.
- No physical FPGA utilization, power, timing closure or comparative hardware savings are asserted in this repository.

## References

- M. Tasleem Khan and Rafi Ahamed Shaik, “Analysis and Implementation of Block Least Mean Square Adaptive Filter using Offset Binary Coding,” IEEE International Symposium on Circuits and Systems (ISCAS), 2018. Reference used in the course project; the present implementation is not a reproduction of the published block architecture.
- S. Haykin, *Adaptive Filter Theory*, 3rd ed., Prentice Hall, 1996.

Potential applications of adaptive FIR filters include channel equalization, echo cancellation, noise suppression and system identification. These applications are background context, not validated use cases for the current fixed-input test.
