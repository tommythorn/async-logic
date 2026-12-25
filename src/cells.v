/*
 * Copyright (c) 2026 Tommy Thorn
 * SPDX-License-Identifier: Apache-2.0
 *
 * Every hazard- or timing-critical piece of control is built here from
 * explicitly instantiated cells, so synthesis cannot restructure it.
 *
 * sta/check.tcl finds these structures BY NAME.  Renaming an instance here
 * makes the timing check fail with "matched nothing" -- fix the script then.
 */
`default_nettype none
/* verilator lint_off UNOPTFLAT */

// Resettable Muller C-elements, characterised in test/cgate_core.sp
module cgate0(output wire q, input wire a, input wire b, input wire reset);
   wire Y, t;
   (* keep *) sg13cmos5l_or2_1   i0(.X(t), .A(a), .B(b));
   (* keep *) sg13cmos5l_a22oi_1 i1(.Y(Y), .A1(a), .A2(b), .B1(q), .B2(t)); // !(ab + q(a+b))
   (* keep *) sg13cmos5l_nor2_1  i2(.Y(q), .A(Y), .B(reset));
endmodule

module cgate1(output wire q, input wire a, input wire b, input wire reset);
   wire Y, t;
   (* keep *) sg13cmos5l_or2_1    i0(.X(t), .A(a), .B(b));
   (* keep *) sg13cmos5l_a22oi_1  i1(.Y(Y), .A1(a), .A2(b), .B1(q), .B2(t));
   (* keep *) sg13cmos5l_nand2b_1 i2(.Y(q), .A_N(reset), .B(Y));
endmodule

module cgate#(parameter init = 1'd0)
   (input wire reset, input wire a, input wire b, output wire q);
   generate
      if (init) begin : g cgate1 c(q, a, b, reset); end
      else      begin : g cgate0 c(q, a, b, reset); end
   endgenerate
endmodule

// Matched delay for a rising request; falls (almost) immediately.
//
// The whole line must be low again before x next rises, or y fires early.
// tt08 ANDed only the end of the line with x, so it needed a low phase as
// long as the line itself.  Here x also gates every SEG'th tap, so the line
// empties in the time of a single segment.
module comp_delay#(parameter delay = 4, parameter SEG = 2)
   (input wire x, output wire y);
   wire [delay:0] c;
   assign c[0] = x;
   assign y    = c[delay];
   localparam TAPS = (delay + SEG - 1) / SEG;
   wire xt; // x to the taps, kept off the C-element's output if there are many
   genvar i;
   generate
      if (TAPS > 2) begin : t
         (* keep *) sg13cmos5l_buf_2 tapdrv(.X(xt), .A(x));
      end else begin : t
         assign xt = x;
      end
      for (i = 0; i < delay; i = i + 1) begin : s
         if (i % SEG == SEG-1 || i == delay-1) begin : e
            wire d;
            (* keep *) sg13cmos5l_dlygate4sd1_1 dly(.X(d), .A(c[i]));
            (* keep *) sg13cmos5l_and2_1        rtz(.X(c[i+1]), .A(d), .B(xt));
         end else begin : e
            (* keep *) sg13cmos5l_dlygate4sd1_1 dly(.X(c[i+1]), .A(c[i]));
         end
      end
   endgenerate
endmodule

// Drive one control signal into n loads through a balanced tree.  The library
// limits fanout to 8; anything above that the flow "repairs" with a lopsided
// chain of buf_1, which cost up to 0.7 ns on latch enables.
module comp_drive#(parameter n = 24)
   (input wire x, output wire [n-1:0] y);
   localparam G = 8;
   wire r;
   genvar i;
   generate
      if (n > G) begin : t
         (* keep *) sg13cmos5l_buf_4 root(.X(r), .A(x));
      end else begin : t
         assign r = x;
      end
      for (i = 0; i < n; i = i + G) begin : b
         wire o;
         (* keep *) sg13cmos5l_buf_4 drv(.X(o), .A(r));
         assign y[(i+G > n ? n : i+G)-1:i] = {(i+G > n ? n-i : G){o}};
      end
   endgenerate
endmodule

// w transparent-high latches.  Only a stage whose *contents* matter at reset
// needs RESETTABLE (cleared to 0); everything else powers up unknown and is
// written before it is read.
module comp_latch#(parameter w = 24, parameter RESETTABLE = 0)
   (input wire reset, input wire en, input wire [w-1:0] d, output wire [w-1:0] q);
   wire [w-1:0] g;
   comp_drive #(w) drive(en, g);
   genvar i;
   generate
      if (RESETTABLE) begin : r
         wire reset_b;
         (* keep *) sg13cmos5l_inv_2 rinv(.Y(reset_b), .A(reset));
         for (i = 0; i < w; i = i + 1) begin : l
            (* keep *) sg13cmos5l_dlhrq_1 lat(.Q(q[i]), .D(d[i]), .GATE(g[i]), .RESET_B(reset_b));
         end
      end else begin : r
         for (i = 0; i < w; i = i + 1) begin : l
            (* keep *) sg13cmos5l_dlhq_1 lat(.Q(q[i]), .D(d[i]), .GATE(g[i]));
         end
      end
   endgenerate
endmodule

// Ripple divider by 2^n.  The input buffer keeps the load on x to one gate.
module freq_div#(parameter n = 8)
   (input wire x, input wire reset, output wire [n:0] c); // c[i] is x / 2^i
   wire       reset_b;
   (* keep *) sg13cmos5l_inv_2 rinv(.Y(reset_b), .A(reset));
   (* keep *) sg13cmos5l_buf_1 inb(.X(c[0]), .A(x));
   genvar i;
   generate
      for (i = 0; i < n; i = i + 1) begin : s
         wire qn;
         (* keep *) sg13cmos5l_dfrbp_1 ff(.Q(c[i+1]), .Q_N(qn), .CLK(c[i]), .D(qn), .RESET_B(reset_b));
      end
   endgenerate
endmodule
/* verilator lint_on UNOPTFLAT */
