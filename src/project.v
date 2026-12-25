/*
 * Copyright (c) 2026 Tommy Thorn
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

`include "tokenflow.h"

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

   parameter          w = 8;
   wire               reset = !rst_n;

   // The same multiplier under four disciplines: x*(x+1) mod 2^w for x = 0, 1, ...
   // One runs at a time; the rest are held in reset.  Change sel, tune and free
   // only in reset.
   //    0  four-phase bundled data    2  Click
   //    1  MOUSETRAP                  3  synchronous
   // `free` ties ack to req on chip, so the multiplier runs at its own speed
   // rather than the pads'.
   wire               ack  = ui_in[0];
   wire               free = ui_in[3];
   wire [1:0]         sel  = ui_in[5:4];
   wire [3:0]         tune = {ui_in[2], uio_in[2], ui_in[7:6]};
   wire [3:0]         en, rq;
   wire [w-1:0]       z1, z2, z3;
   genvar             v;
   generate
      for (v = 0; v < 4; v = v + 1) begin : sel_en
         wire hit = sel == v;
         (* keep *) sg13cmos5l_and2_1 a(.X(en[v]), .A(rst_n), .B(hit));
      end
   endgenerate

   wire `chan         ou_ch;
   wire               reset0 = !en[0];
   tokenflow #(w) tokenflow_inst(reset0, ou_ch);
   assign rq[0] = ou_ch`req;
   (* keep *) sg13cmos5l_mux2_1 freerun(.X(ou_ch`ack), .A0(ack), .A1(ou_ch`req), .S(free));

   mt_mult    #(w) mt(en[1], ack, free, rq[1], z1);
   click_mult #(w) ck(en[2], ack, free, rq[2], z2);
   sync_mult  #(w) sy(en[3], ack, free, clk, tune, rq[3], z3);

   // The two-phase variants change data and req at about the same time
   wire               rq2, rq2d, req;
   wire [w-1:0]       data = sel == 0 ? ou_ch`data : sel == 1 ? z1 : sel == 2 ? z2 : z3;
   (* keep *) sg13cmos5l_mux4_1 k_rq(.X(rq2), .A0(1'b0), .A1(rq[1]), .A2(rq[2]), .A3(rq[3]), .S0(sel[0]), .S1(sel[1]));
   comp_line #(7) k_dout(rq2, rq2d);
   (* keep *) sg13cmos5l_or2_1 k_req(.X(req), .A(rq2d), .B(rq[0]));
   wire [w+7:0]       wide = {8'd0, data};
   wire [7:0]         result = wide[7:0] ^ 8'(wide >> 8);

   wire               err;
   res_check chk(rst_n, req, sel != 0, ui_in[1], result, err);

   // x repeats every 256 results, so although results take varying time, this
   // output is strictly periodic: its period is 256 average results.  A
   // two-phase req has half as many cycles, hence the earlier tap.
   wire [8:0]         qd;
   freq_div #(8) qdiv(req, reset, qd);
   wire               req_div = sel == 0 ? qd[8] : qd[7];

   // Bringup ladder: three-stage ring oscillator and the two C-elements
   wire q1, q2, q3, q1d, q2d, q3d;
   wire cgate0_q, cgate1_q;

   /* verilator lint_off UNOPTFLAT */
   (* keep *) sg13cmos5l_inv_1         inv1(.Y(q1),  .A(q3d));
   (* keep *) sg13cmos5l_dlygate4sd1_1 dly1(.X(q1d), .A(q1));
   (* keep *) sg13cmos5l_inv_1         inv2(.Y(q2),  .A(q1d));
   (* keep *) sg13cmos5l_dlygate4sd1_1 dly2(.X(q2d), .A(q2));
   (* keep *) sg13cmos5l_inv_1         inv3(.Y(q3),  .A(q2d));
   (* keep *) sg13cmos5l_dlygate4sd1_1 dly3(.X(q3d), .A(q3));

   wire [10:0] rd;
   wire        ring_div = rd[10];
   freq_div #(10) rdiv(q3d, reset, rd); // ~1.1 GHz -> ~1.1 MHz

   (* keep *) cgate0 cgate0_inst(cgate0_q, ui_in[1], ui_in[2], reset);
   (* keep *) cgate1 cgate1_inst(cgate1_q, ui_in[1], ui_in[2], reset);
   /* verilator lint_on UNOPTFLAT */

   assign uio_oe      = 8'b1111_1011;
   assign uo_out      = {result[6:0], req};
   assign uio_out[0]  = result[7];
   assign uio_out[1]  = req_div;
   assign uio_out[2]  = 0;
   assign uio_out[3]  = err;
   assign uio_out[4]  = ring_div;
   assign uio_out[5]  = cgate0_q;
   assign uio_out[6]  = cgate1_q;
   assign uio_out[7]  = ^{ena, clk, rst_n, ui_in, uio_in}; // Keeps every input connected
endmodule
