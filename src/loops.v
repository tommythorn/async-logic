/*
 * Copyright (c) 2026 Tommy Thorn
 * SPDX-License-Identifier: Apache-2.0
 *
 * The multiplier of tokenflow.v under three other disciplines, for comparison:
 *
 *   mt_mult     MOUSETRAP: two-phase bundled data, two latch stages
 *   click_mult  Click: two-phase bundled data, one flop stage
 *   sync_mult   synchronous, one flop stage, clocked by a tunable on-chip ring
 *
 * All do the same work per trip around the loop as the four-phase version, and
 * take the same number of trips:
 *
 *   if b == 0:  output c;  a = b = c = x;  x = x + 1
 *   else:       two mulsteps
 *
 * They reset to {a,b,c} = 0 and x = 1, which is x = 0 already multiplied out.
 *
 * req and ack are two-phase: req toggles once per result, and ack must follow.
 * Results are registered, so the loop runs on until the NEXT result is ready.
 *
 * Instances named k_* are control: the resizer leaves them alone, and
 * sta/loops.py finds them by name.
 */
`default_nettype none
/* verilator lint_off UNOPTFLAT */

module kstep#(parameter w = 8)
   (input  wire [w-1:0] a, b, c, output wire [w-1:0] a2, b2, c2);
   assign a2 = a << 1;
   assign b2 = b >> 1;
   assign c2 = c + (a & {w{b[0]}});
endmodule

// Matched delay for two-phase signalling: both edges count, nothing to reset
module comp_line#(parameter n = 4)
   (input wire x, output wire y);
   wire [n:0] c;
   assign c[0] = x;
   assign y    = c[n];
   genvar i;
   generate
      for (i = 0; i < n; i = i + 1) begin : s
         (* keep *) sg13cmos5l_dlygate4sd1_1 dly(.X(c[i+1]), .A(c[i]));
      end
   endgenerate
endmodule

module lat_bank#(parameter w = 8, parameter RST = 1)
   (input wire [w-1:0] g, input wire reset_b, input wire [w-1:0] d, output wire [w-1:0] q);
   genvar i;
   generate
      if (RST) begin : r
         wire [w-1:0] rb;
         comp_drive #(w) k_rb(reset_b, rb);
         for (i = 0; i < w; i = i + 1) begin : l
            (* keep *) sg13cmos5l_dlhrq_1 lat(.Q(q[i]), .D(d[i]), .GATE(g[i]), .RESET_B(rb[i]));
         end
      end else begin : r
         for (i = 0; i < w; i = i + 1) begin : l
            (* keep *) sg13cmos5l_dlhq_1 lat(.Q(q[i]), .D(d[i]), .GATE(g[i]));
         end
      end
   endgenerate
endmodule

module ff_bank#(parameter w = 8)
   (input wire [w-1:0] ck, input wire reset_b, input wire [w-1:0] d, output wire [w-1:0] q);
   wire [w-1:0] rb;
   comp_drive #(w) k_rb(reset_b, rb);
   genvar i;
   generate
      for (i = 0; i < w; i = i + 1) begin : l
         (* keep *) sg13cmos5l_dfrbpq_1 ff(.Q(q[i]), .D(d[i]), .CLK(ck[i]), .RESET_B(rb[i]));
      end
   endgenerate
endmodule

/*
 * MOUSETRAP.  A stage is transparent while empty, and shuts behind the token.
 *
 *       +--> A ==b == 0==> B ==two mulsteps, reload==+
 *       +--------------------------------------------+
 *
 * B sits where it does because of the carries.  With no latch between them, the
 * second mulstep's ripple follows close behind the first's, and both take little
 * longer than one.  A latch between the mulsteps would wait out each in full.
 *
 * da and nb are the stages' done bits; nb is stored inverted, which is what puts
 * one token in the ring.  A holds the token when da == nb, B when da != nb, and
 * whoever holds it is shut, so the two enables are complementary.
 */
module mt_mult#(parameter w = 8,
                parameter DA = 4,   // A -> b == 0 -> B
                parameter DB = 18)  // B -> two mulsteps, reload -> A
   (input wire reset_b, input wire ack, input wire free,
    output wire req, output wire [w-1:0] z);
   localparam N = 4*w;
   wire [w-1:0] ax, axi, aa, ab, ac, bx, ba, bb, bc, sa, sb, sc, ta, tb, tc, nx;
   wire         bt, da, nb, da_l, nb_l, nda_l, full_b, ea, xeb, xebd, eb, ok, oack;
   wire [N+1:0] gb;
   wire [N:0]   ga;

   // Control.  A stays shut while a result is waiting to be acknowledged.
   (* keep *) sg13cmos5l_xor2_1  k_xa(.X(full_b), .A(da), .B(nb));
   (* keep *) sg13cmos5l_xnor2_1 k_ok(.Y(ok), .A(req), .B(oack));
   (* keep *) sg13cmos5l_and2_1  k_ea(.X(ea), .A(full_b), .B(ok));
   (* keep *) sg13cmos5l_xnor2_1 k_xb(.Y(xeb), .A(da), .B(nb));
   (* keep *) sg13cmos5l_dlygate4sd1_1 k_ebd(.X(xebd), .A(xeb));
   (* keep *) sg13cmos5l_and2_1  k_eb(.X(eb), .A(xeb), .B(xebd)); // opens late, shuts at once
   comp_drive #(N+1) k_ta(ea, ga);
   comp_drive #(N+2) k_tb(eb, gb);
   comp_line #(DA) k_la(da, da_l);
   comp_line #(DB) k_lb(nb, nb_l);
   (* keep *) sg13cmos5l_inv_1 k_inv(.Y(nda_l), .A(da_l));
   (* keep *) sg13cmos5l_dlhrq_1 k_da(.Q(da), .D(nb_l),  .GATE(ga[N]),   .RESET_B(reset_b));
   (* keep *) sg13cmos5l_dlhrq_1 k_nb(.Q(nb), .D(nda_l), .GATE(gb[N+1]), .RESET_B(reset_b));

   // A -> B.  B is open in reset and shuts the moment reset ends, so it must NOT be
   // reset itself: it would shut before it had caught up with A.
   assign ax = {axi[w-1:1], ~axi[0]};
   lat_bank #(N+1, 0) b(gb[N:0], reset_b, {ab == 0, ax, aa, ab, ac}, {bt, bx, ba, bb, bc});

   // B -> A.  Bit 0 of x is kept inverted, so that x resets to 1
   // bt gates the result latches, so its fanout must not slow it down.
   kstep #(w) s1(ba, bb, bc, sa, sb, sc);
   kstep #(w) s2(sa, sb, sc, ta, tb, tc);
   wire [3*w-1:0] ld, nabc;
   comp_drive #(3*w) k_ld(bt, ld);
   assign nabc = ({bx, bx, bx} & ld) | ({ta, tb, tc} & ~ld);
   assign nx = bx + {{w-1{1'b0}}, ld[0]};
   lat_bank #(N) a(ga[N-1:0], reset_b,
                   {nx[w-1:1], ~nx[0], nabc},
                   {axi, aa, ab, ac});

   // Results leave B alongside, into latches that open only with A and bt.
   // req toggles once they have shut.
   wire         eo, ckr, nreq;
   wire [w-1:0] go;
   (* keep *) sg13cmos5l_and2_1 k_eo(.X(eo), .A(ga[0]), .B(bt)); // ga, not ea: bt needs the time
   comp_drive #(w) k_to(eo, go);
   lat_bank #(w) o(go, reset_b, bc, z);
   (* keep *) sg13cmos5l_inv_1  k_ckr(.Y(ckr), .A(ea));
   (* keep *) sg13cmos5l_xor2_1 k_nreq(.X(nreq), .A(req), .B(bt));
   (* keep *) sg13cmos5l_dfrbpq_1 k_req(.Q(req), .D(nreq), .CLK(ckr), .RESET_B(reset_b));
   (* keep *) sg13cmos5l_mux2_1 k_free(.X(oack), .A0(ack), .A1(req), .S(free));
endmodule

// The loop body as a single flop stage, shared by Click and synchronous
module ff_loop#(parameter w = 8)
   (input wire [5*w:0] ck, input wire reset_b, output wire req, output wire [w-1:0] z);
   wire [w-1:0] x, xi, a, b, c, sa, sb, sc, ta, tb, tc, nx;
   wire         t = b == 0;
   kstep #(w) s1(a, b, c, sa, sb, sc);
   kstep #(w) s2(sa, sb, sc, ta, tb, tc);
   assign x  = {xi[w-1:1], ~xi[0]};
   assign nx = x + {{w-1{1'b0}}, t};
   wire [4*w-1:0] ld;
   comp_drive #(4*w) k_ld(t, ld);
   ff_bank #(5*w+1) r(ck, reset_b,
                      {req ^ t, nx[w-1:1], ~nx[0],
                       ({c, x, x, x} & ld) | ({z, ta, tb, tc} & ~ld)},
                      {req, xi, z, a, b, c});
endmodule

/*
 * Click.  With one token and flops, one stage is enough: it hands the token to
 * itself.  The request is the phase bit, inverted, after a matched delay.
 */
module click_mult#(parameter w = 8,
                   parameter D  = 17,  // the whole loop body, plus setup
                   parameter DS = 6)   // reset release -> first click
   (input wire reset_b, input wire ack, input wire free,
    output wire req, output wire [w-1:0] z);
   wire         p, np, r, full, ok, oack, run, fire;
   wire [5*w+1:0] ck;
   (* keep *) sg13cmos5l_xor2_1  k_full(.X(full), .A(r), .B(p));
   (* keep *) sg13cmos5l_xnor2_1 k_ok(.Y(ok), .A(req), .B(oack));
   (* keep *) sg13cmos5l_and3_1  k_fire(.X(fire), .A(full), .B(ok), .C(run));
   comp_drive #(5*w+2) k_ck(fire, ck);
   (* keep *) sg13cmos5l_dfrbp_1 k_p(.Q(p), .Q_N(np), .D(np), .CLK(ck[5*w+1]), .RESET_B(reset_b));
   comp_line #(D)  k_l(np, r);
   comp_line #(DS) k_run(reset_b, run);
   (* keep *) sg13cmos5l_mux2_1  k_free(.X(oack), .A0(ack), .A1(req), .S(free));
   ff_loop #(w) l(ck[5*w:0], reset_b, req, z);
endmodule

/*
 * Synchronous.  tune = 0 takes the clock from a pin; 1..15 from a ring, slower
 * with each step, from too fast to work to comfortably slow.  The clock is gated while a result awaits its ack.
 */
module sync_mult#(parameter w = 8,
                  parameter D  = 2,   // fixed part of the ring
                  parameter DS = 6)
   (input wire reset_b, input wire ack, input wire free,
    input wire clk, input wire [3:0] tune,
    output wire req, output wire [w-1:0] z);
   wire         run, ro, r0, r1, r2, r3, r4, d1, d2, d4, d8, cks, ckr, gck, go, same, a1, a2, ringon;
   wire [5*w:0] ck;
   comp_line #(DS) k_run(reset_b, run);
   // Ring
   (* keep *) sg13cmos5l_nand2_1 k_ro(.Y(ro), .A(run), .B(r4));
   comp_line #(D) k_l(ro, r0);
   (* keep *) sg13cmos5l_buf_1 k_u1(.X(d1), .A(r0));
   (* keep *) sg13cmos5l_mux2_1 k_m1(.X(r1), .A0(r0), .A1(d1), .S(tune[0]));
   (* keep *) sg13cmos5l_dlygate4sd1_1 k_u2(.X(d2), .A(r1));
   (* keep *) sg13cmos5l_mux2_1 k_m2(.X(r2), .A0(r1), .A1(d2), .S(tune[1]));
   comp_line #(2) k_u4(r2, d4);
   (* keep *) sg13cmos5l_mux2_1 k_m4(.X(r3), .A0(r2), .A1(d4), .S(tune[2]));
   comp_line #(4) k_u8(r3, d8);
   (* keep *) sg13cmos5l_mux2_1 k_m8(.X(r4), .A0(r3), .A1(d8), .S(tune[3]));
   // Clock select, gate and tree
   assign ringon = tune != 0;
   (* keep *) sg13cmos5l_mux2_1 k_cks(.X(cks), .A0(clk), .A1(ro), .S(ringon));
   (* keep *) sg13cmos5l_buf_2  k_ckr(.X(ckr), .A(cks));
   (* keep *) sg13cmos5l_lgcp_1 k_cg(.GCLK(gck), .CLK(ckr), .GATE(go));
   comp_drive #(5*w+1) k_ck(gck, ck);
   // Ack is asynchronous to the clock: synchronise it
   (* keep *) sg13cmos5l_dfrbpq_1 k_a1(.Q(a1), .D(ack), .CLK(ckr), .RESET_B(reset_b));
   (* keep *) sg13cmos5l_dfrbpq_1 k_a2(.Q(a2), .D(a1),  .CLK(ckr), .RESET_B(reset_b));
   (* keep *) sg13cmos5l_xnor2_1 k_same(.Y(same), .A(req), .B(a2));
   (* keep *) sg13cmos5l_or2_1   k_go(.X(go), .A(same), .B(free));
   ff_loop #(w) l(ck, reset_b, req, z);
endmodule

/*
 * Checks every result at full speed, where the pins cannot follow.  Results are
 * x*(x+1), so they grow by 2, 4, 6, ...: e predicts the upper bits of the next one
 * and m is the next step.  One wrong, missing or repeated result sets err, which
 * stays set until reset.  poke claims the results are odd: err must then come on.
 */
module res_check#(parameter D = 1)  // two-phase: time for the comparison
   (input wire rst_n, input wire req, input wire twophase, input wire poke,
    input wire [7:0] data, output wire err);
   wire        nreq, r1, r2, pulse, tick;
   wire [14:0] ck;
   wire [6:0]  e, mi, m, m1;
   // Four-phase: compare as req falls.  Data is good until ack has fallen too, and
   // the comparison has had the time req was high.
   (* keep *) sg13cmos5l_inv_1 k_n(.Y(nreq), .A(req));
   // Two-phase: a pulse a while after every edge of req
   comp_line #(D) k_l(req, r1);
   comp_line #(3) k_w(r1, r2);
   (* keep *) sg13cmos5l_xor2_1 k_p(.X(pulse), .A(r1), .B(r2));
   (* keep *) sg13cmos5l_mux2_1 k_m(.X(tick), .A0(nreq), .A1(pulse), .S(twophase));
   comp_drive #(15) k_ck(tick, ck);
   assign m  = {mi[6:1], ~mi[0]}; // resets to 1
   assign m1 = m + 7'd1;
   ff_bank #(15) r(ck, rst_n, {err | (data != {e, poke}), e + m, m1[6:1], ~m1[0]}, {err, e, mi});
endmodule
/* verilator lint_on UNOPTFLAT */
