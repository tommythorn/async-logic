/*
 * Copyright (c) 2024-2026 Tommy Thorn
 * SPDX-License-Identifier: Apache-2.0
 *
 * Ported from tt08-maxbw; see docs/info.md for what was wrong there.
 * Four-phase bundled data.  Data must be stable from before req rises until
 * ack falls.
 *
 * The `delay` parameters are not guesses: `make -C sta` checks each of them
 * against the data path it shadows, at every corner.
 */
/* verilator lint_off UNOPTFLAT */
`default_nettype none

`include "tokenflow.h"

`ifdef SIM
// Handshake checker: 00 -> 10 -> 11 -> 01 -> 00, with data stable while req|ack
module check#(parameter id = "??", parameter w = 32)
   (input wire reset, input wire `chan x);
   reg `chan prev;
   integer   violations = 0;
   reg       armed = 0;  // power-up is all X until the first reset
   always @(posedge reset) armed = 1;
   always @(x or reset) begin
      if (armed && reset === 1'b0) begin
         case ({prev`req, prev`ack, x`req, x`ack})
           4'b0000, 4'b1010, 4'b1111, 4'b0101,
           4'b0010, 4'b1011, 4'b1101, 4'b0100: ;
           default: begin
              violations = violations + 1;
              $display("%0t %0s: VIOLATION handshake %b -> %b", $time, id, prev`ctl, x`ctl);
           end
         endcase
         if ((prev`req | prev`ack) && (x`req | x`ack) && prev`data !== x`data) begin
            violations = violations + 1;
            $display("%0t %0s: VIOLATION data %h -> %h while ctl=%b", $time, id, prev`data, x`data, x`ctl);
         end
      end
      prev = x;
   end
endmodule
`endif

// Latch stage.  `valid` stages come out of reset holding a token, with the
// latch *transparent* -- so the token's value is whatever the PRECEDING stage
// holds, and it is that stage which needs RESETTABLE.
module comp_elem#(parameter w = 100,
                  parameter valid = 1'd0,
                  parameter RESETTABLE = 0,
                  parameter delay = 2)
   (input wire reset,
    inout wire `chan x,
    inout wire `chan y);

   wire ack, nyack;
   (* keep *) sg13cmos5l_inv_1 nack(.Y(nyack), .A(y`ack));
   cgate#(valid)               cg(reset, x`req, nyack, ack);
   assign x`ack = ack;

   comp_delay #(delay)          d0(ack, y`req);
   comp_latch #(w, RESETTABLE)  dp(reset, ack, x`data, y`data);
endmodule

// Data-less stage: no bundling constraint, hence no delay
module comp_elem0#(parameter valid = 1'd0)
   (input wire reset,
    inout wire `ctl x,
    inout wire `ctl y);

   wire ack, nyack;
   (* keep *) sg13cmos5l_inv_1 nack(.Y(nyack), .A(y`ack));
   cgate#(valid)               cg(reset, x`req, nyack, ack);
   assign x`ack = ack;
   assign y`req = ack;
endmodule

module comp_fork#(parameter w = 32)
   (input wire reset,
    inout wire `chan x,
    inout wire `chan y, inout wire `chan z);
   assign y`data = x`data;
   assign z`data = x`data;
   assign y`req = x`req;
   assign z`req = x`req;
   cgate cg(reset, y`ack, z`ack, x`ack);
endmodule

// we need comp_fork0 because Verilog is stupid and can't handle emptiness
module comp_fork0#(parameter w = 32)
   (input wire reset,
    inout wire `chan x,
    inout wire `chan y, inout wire `ctl z);
   assign y`data = x`data;
   assign y`req = x`req;
   assign z`req = x`req;
   cgate cg(reset, y`ack, z`ack, x`ack);
endmodule

// See fork0 for why we need join0
module comp_join0#(parameter w = 32)
   (input wire reset,
    inout wire `chan x, inout wire `ctl y,
    inout wire `chan z);
   assign x`ack = z`ack;
   assign y`ack = z`ack;
   assign z`data = x`data;
   cgate cg(reset, x`req, y`req, z`req);
endmodule

// Merge.  Requires that x and y never both hold a *token*, but NOT that their
// handshakes are separated in time: y may request while z is still finishing
// x's handshake.  That does happen here (fork i9 releases the next input
// before the environment has acknowledged the output), and the tt08 merge,
// which looked at the raw requests, then acknowledged a token it had never
// forwarded and deadlocked.
//
// So a request is only admitted while z is idle:
//    xg rises when x.req & !z.ack, and falls when !x.req & z.ack
// xg must fall before z.ack does, so xg and yg are mutually exclusive.
// The data select remembers the last side admitted, holding z.data through
// the trailing ack.  `delay` covers xg/yg -> select -> z.data.
module comp_merge#(parameter w = 32, parameter delay = 4)
   (input wire reset,
    inout wire `chan x, inout wire `chan y,
    inout wire `chan z);

   wire nzack, zack, xg, yg, nyg, sel, zreq;
   wire [w-1:0] s;
   (* keep *) sg13cmos5l_inv_2 nack(.Y(nzack), .A(z`ack));
   (* keep *) sg13cmos5l_inv_1 aack(.Y(zack), .A(nzack)); // spares the C-element driving z.ack
   cgate cgx(reset, x`req, nzack, xg);
   cgate cgy(reset, y`req, nzack, yg);
   cgate cgxa(reset, xg, zack, x`ack);
   cgate cgya(reset, yg, zack, y`ack);

   (* keep *) sg13cmos5l_or2_1 oreq(.X(zreq), .A(xg), .B(yg));
   comp_delay #(delay, 1) d0(zreq, z`req); // SEG 1: its low phase is the shortest

   (* keep *) sg13cmos5l_inv_1 ny(.Y(nyg), .A(yg));
   cgate cgs(reset, xg, nyg, sel);
   comp_drive #(w) sd(sel, s);
   genvar i;
   generate
      for (i = 0; i < w; i = i + 1) begin : m
         (* keep *) sg13cmos5l_mux2_1 mx(.X(z[i+2]), .A0(y[i+2]), .A1(x[i+2]), .S(s[i]));
      end
   endgenerate

`ifdef SIM
   always @(posedge xg or posedge yg) if (!reset && xg && yg)
     $display("%0t VIOLATION merge admitted both sides", $time);
`endif
endmodule

// comp_bdemux is like demux except the control comes bundled with
// data and doesn't have its own handshake (this is cheaper).
// The control must be stable before ctlx.req rises.
module comp_bdemux#(parameter w = 32)
   (inout wire [w+2:0] ctlx,
    inout wire `chan y, inout wire `chan z);

   (* keep *) sg13cmos5l_or2_1   oack(.X(ctlx`ack), .A(y`ack), .B(z`ack));
   (* keep *) sg13cmos5l_nor2b_1 yreq(.Y(y`req), .A(ctlx[w+2]), .B_N(ctlx`req));
   (* keep *) sg13cmos5l_and2_1  zreq(.X(z`req), .A(ctlx[w+2]), .B(ctlx`req));
   assign y`data = ctlx`data;
   assign z`data = ctlx`data;
endmodule

module comp_add1#(parameter w = 32)
   (inout wire `chan x,
    inout wire `chan y);

   assign x`ack = y`ack;
   assign y`req = x`req;
   assign y`data = x`data + 1'b1;
endmodule

// Multiplication step (XXX doesn't take advantage of skipping add)
//
// if (b&1) == 1:
//   c += a
// a *= 2
// b /= 2
module mulstep#(parameter w = 32)
   (inout wire `chan3 abc,
    inout wire `chan3 new_abc);
   wire [w-1:0] a = abc`data2;
   wire [w-1:0] b = abc`data1;
   wire [w-1:0] c = abc`data;
   wire [w-1:0] new_c = c + (a & {w{b[0]}});
   assign abc`ack = new_abc`ack;
   assign new_abc[3*w+1:2] = {a << 1, b >> 1, new_c};
   assign new_abc`req = abc`req;
endmodule

module loop_cond#(parameter w = 32)
   (inout wire `chan3 abc,
    inout wire [3*w+2:0] tabc);
   wire         t = abc`data1 != 0;
   assign abc`ack = tabc`ack;
   assign tabc[3*w+2:2] = {t, abc[3*w+1:2]};
   assign tabc`req = abc`req;
endmodule

/*
 * x = 0
 * loop:
 *   a = b = c = x;  x = x + 1
 *   while b != 0:
 *     twice: if (b&1) == 1: c += a
 *            a *= 2; b /= 2
 *   output (c)
 */
module tokenflow#(parameter w = 16,
                  // Matched delays, in dlygate4sd1_1; checked by sta/
                  parameter D_INC  = 6,  // ii3: counter -> +1 -> ii1, and -> merge -> i3
                  parameter D_CNT  = 2,  // ii1, ii2: latch to latch
                  parameter D_MRG  = 2,  // merge: select -> i3
                  parameter D_COND = 8,  // i3: b != 0 -> demux
                  parameter D_MUL  = 12,  // i6, i8: mulstep
                  parameter D_BACK = 2,  // i78: -> merge
                  parameter D_OUT  = 4)  // output skew budget
   (input wire reset, inout wire `chan ou_ch);

   // The resizer cannot buffer nets that end at protected cells
   wire [2:0] rs;
   genvar     k;
   generate
      for (k = 0; k < 3; k = k + 1) begin : k_rs
         (* keep *) sg13cmos5l_buf_2 b(.X(rs[k]), .A(reset));
      end
   endgenerate

   wire `chan3 in_ch, ou_ch3;
   wire `chan ci0, ci1, ci2, ci3, ci4, counter_ch;

/*
     _______________________________________________________
    v                                                       \
   comp_add1 -> comp_elem -> comp_elem -> comp_elemV -> comp_fork -> in_ch
*/
   comp_add1 #(w)                                        ii0(ci0, ci1);
   comp_elem #(.w(w), .delay(D_CNT))                     ii1(rs[0], ci1, ci2);
   comp_elem #(.w(w), .delay(D_CNT), .RESETTABLE(1))     ii2(rs[0], ci2, ci3);
   comp_elem #(.w(w), .delay(D_INC), .valid(1'd1))       ii3(rs[0], ci3, ci4);
   comp_fork #(w)                                        ii4(rs[0], ci4, ci0, counter_ch);

   // Replicate c to (c,c,c)
   assign in_ch`data = counter_ch`data;
   assign in_ch`data1 = counter_ch`data;
   assign in_ch`data2 = counter_ch`data;
   assign in_ch`req = counter_ch`req;
   assign counter_ch`ack = in_ch`ack;

   // Truncate the (a,b,c) triple data down to just c
   assign ou_ch`data = ou_ch3`data;
   assign ou_ch3`ack = ou_ch`ack;
   comp_delay #(D_OUT) dout(ou_ch3`req, ou_ch`req);

   wire `chan3 c1, c2, c3, c5, c54, c55, c6, c7, c8, c9;
   wire [3*w+2:0] tc4; // Bundled control + data
   wire `ctl c10ctl, c11ctl, c12ctl;

   // while b != 0
   comp_join0 #(.w(3*w))                   i1(rs[1], in_ch, c12ctl, c1);

   comp_merge #(.w(3*w), .delay(D_MRG))    i2(rs[1], c8, c1, c2);
   comp_elem  #(.w(3*w), .delay(D_COND))   i3(rs[2], c2, c3);
   loop_cond  #(.w(w))                     i4(c3, tc4);
   comp_bdemux#(.w(3*w))                   i5(tc4, c9, c5);
   comp_elem  #(.w(3*w), .delay(D_MUL))    i6(rs[2], c5, c6);
   mulstep    #(.w(w))                     i7(c6, c7);
   comp_elem  #(.w(3*w), .delay(D_MUL))    i8(rs[2], c7, c54);
   mulstep    #(.w(w))                     i77(c54, c55);
   comp_elem  #(.w(3*w), .delay(D_BACK))   i78(rs[2], c55, c8);

   comp_fork0 #(.w(3*w))                   i9(rs[2], c9, ou_ch3, c10ctl);
   comp_elem0                              i10(rs[2], c10ctl, c11ctl);
   comp_elem0 #(.valid(1'd1))              i11(rs[2], c11ctl, c12ctl);

`ifdef SIM
   check #("ci1", w)  k1(reset, ci1);
   check #("ci2", w)  k2(reset, ci2);
   check #("ci3", w)  k3(reset, ci3);
   check #("ci4", w)  k4(reset, ci4);
   check #("c1", 3*w) k5(reset, c1);
   check #("c2", 3*w) k6(reset, c2);
   check #("c3", 3*w) k7(reset, c3);
   check #("c5", 3*w) k8(reset, c5);
   check #("c6", 3*w) k9(reset, c6);
   check #("c7", 3*w) k10(reset, c7);
   check #("c54", 3*w) k11(reset, c54);
   check #("c55", 3*w) k12(reset, c55);
   check #("c8", 3*w) k13(reset, c8);
   check #("c9", 3*w) k14(reset, c9);
   check #("ou", w)   k15(reset, ou_ch);
`endif
endmodule
