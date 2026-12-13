/*
 * Copyright (c) 2026 Tommy Thorn
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_tommythorn_async_logic (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

   // All output pins must be assigned. If not used, assign to 0.
   assign uio_out = 0;
   assign uio_oe  = 0;

   // List all unused inputs to prevent warnings
   (* keep *) wire _unused = &{ena, clk, rst_n, 1'b0};

   // Silly Three-Stage Ring Oscillator
   (* keep *) wire q1, q2, q3, q1d, q2d, q3d;
   assign uo_out[7:1] = 0;
   assign uo_out[0] = q3d;

   /* verilator lint_off UNOPTFLAT */
   (* keep *) sg13cmos5l_inv_1         inv1(.Y(q1),  .A(q3d));
   (* keep *) sg13cmos5l_dlygate4sd1_1 dly1(.X(q1d), .A(q1));
   (* keep *) sg13cmos5l_inv_1         inv2(.Y(q2),  .A(q1d));
   (* keep *) sg13cmos5l_dlygate4sd1_1 dly2(.X(q2d), .A(q2));
   (* keep *) sg13cmos5l_inv_1         inv3(.Y(q3),  .A(q2d));
   (* keep *) sg13cmos5l_dlygate4sd1_1 dly3(.X(q3d), .A(q3));
   /* verilator lint_on UNOPTFLAT */
endmodule
