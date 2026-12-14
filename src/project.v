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

   // Silly Three-Stage Ring Oscillator
   wire q1, q2, q3, q1d, q2d, q3d;
   wire cgate0_q, cgate1_q;

   /* verilator lint_off UNOPTFLAT */
   (* keep *) sg13cmos5l_inv_1         inv1(.Y(q1),  .A(q3d));
   (* keep *) sg13cmos5l_dlygate4sd1_1 dly1(.X(q1d), .A(q1));
   (* keep *) sg13cmos5l_inv_1         inv2(.Y(q2),  .A(q1d));
   (* keep *) sg13cmos5l_dlygate4sd1_1 dly2(.X(q2d), .A(q2));
   (* keep *) sg13cmos5l_inv_1         inv3(.Y(q3),  .A(q2d));
   (* keep *) sg13cmos5l_dlygate4sd1_1 dly3(.X(q3d), .A(q3));

   (* keep *) cgate0 cgate0_inst(cgate0_q, ui_in[0], ui_in[1], !rst_n);
   (* keep *) cgate1 cgate1_inst(cgate1_q, ui_in[0], ui_in[1], !rst_n);
   /* verilator lint_on UNOPTFLAT */

   // All output pins must be assigned. If not used, assign to 0.
   assign uio_out     = 0;
   assign uio_oe      = 0;
   assign uo_out[0]   = q3d;
   assign uo_out[1]   = ^{ena, clk, rst_n, ui_in, uio_in}; // List all unused inputs to prevent errors
   assign uo_out[2]   = cgate0_q;
   assign uo_out[3]   = cgate1_q;
   assign uo_out[7:4] = 0;
endmodule

module cgate0(output q,
              input  a,
              input  b,
              input  reset);
   wire Y, t;
   sg13cmos5l_or2_1   i0(t, a, b);       // a + b
   sg13cmos5l_a22oi_1 i1(Y, a, b, q, t); // !(ab + q(a+b)) = !(ab + qa + qb)
   sg13cmos5l_nor2_1  i2(q, Y, reset);   // !(!(ab + qa + qb) + reset) = (ab + qa + qb) * !reset
endmodule

module cgate1(output q,
              input  a,
              input  b,
              input  reset);
   wire Y, t;
   sg13cmos5l_or2_1    i0(t, a, b);       // a + b
   sg13cmos5l_a22oi_1  i1(Y, a, b, q, t); // !(ab + q(a+b)) = !(ab + qa + qb)
   sg13cmos5l_nand2b_1 i2(q, reset, Y);   // (ab + qa + qb) | reset
endmodule
