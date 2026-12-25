// Self-checking bench: runs against the RTL with test/cells_sim.v, and against
// the synthesised netlist with SDF back-annotation (-DSDF="file").
`timescale 1ps/1ps
`default_nettype none
module tb_flow;
   parameter ACK = 0;       // environment ack latency, ps
   parameter FREE = 0;      // 1: chip acknowledges itself (ui_in[3]); ACK must be 0
   parameter SEL  = 0;      // 0 four-phase, 1 MOUSETRAP, 2 Click, 3 synchronous
   parameter TUNE = 15;     // synchronous: 0 clock from the pin, 1..15 ring, 15 slowest
   parameter CLKP = 20000;  // pin clock period, ps
   parameter POKE = 0;      // 1: tell the on-chip checker the results are odd
   parameter N   = 300;     // outputs to check
   parameter W   = 8;
   reg        rst_n, ack, clk;
   wire [3:0] tune = TUNE;
   wire [1:0] sel  = SEL;
   wire       four = SEL == 0;
   wire [7:0] uo, uio, oe;
   wire       req = uo[0];
   wire [7:0] got = {uio[0], uo[7:1]};
   integer    n = 0, bad = 0;
   reg [63:0] exp;
   reg [7:0]  first;
   integer    div_at = -1, div_n = 0;  // results between the req divider's rises
   realtime   div_t = 0;
   realtime   t0 = 0, last = 0;

   tt_um_tommythorn_async_logic dut
     (.ui_in({tune[1:0], sel, FREE != 0, tune[3], POKE != 0, ack & (FREE == 0)}), .uo_out(uo), .uio_in({5'd0, tune[2], 2'd0}), .uio_out(uio), .uio_oe(oe),
      .ena(1'b1), .clk(clk), .rst_n(rst_n));

   initial begin clk = 0; if (SEL == 3 && TUNE == 0) forever #(CLKP/2) clk = ~clk; end

`ifdef SDF
   initial $sdf_annotate(`SDF, dut);
`endif

   function [7:0] expect_of(input integer k);
      reg [63:0] r;
      begin
         // x is a w-bit counter
         r = k & ((64'd1 << W) - 1);
         r = (r * r + r) & ((64'd1 << W) - 1);
         expect_of = r ^ (r >> 8);
      end
   endfunction

   always @(req) if (rst_n === 1) begin
      if (req === 1 || (req === 0 && !four)) begin // two-phase: every edge is a result
         first = got;   // data must be right AT the req edge, and stay right
         if (got !== expect_of(n)) begin
            bad = bad + 1;
            if (bad <= 3) $display("%0t output %0d: got %0d, expected %0d", $time, n, got, expect_of(n));
         end
         if (n == 0) t0 = $realtime;
         n = n + 1; last = $realtime;
      end else if (req !== 0) begin bad = bad + 1; if (bad <= 3) $display("%0t req is %b", $time, req); end
   end
   always @(got) if (rst_n === 1 && (four ? req | ack : req ^ ack) && n > 0 && got !== first) begin
      bad = bad + 1;
      if (bad <= 3) $display("%0t data moved during handshake", $time);
   end
   always @(posedge uio[1]) if (rst_n === 1 && n > 0) begin
      if (div_at >= 0 && div_n == 0) begin div_n = n - div_at; div_t = $realtime - div_t; end
      else if (div_at < 0) begin div_at = n; div_t = $realtime; end
   end
   always @(req) if (rst_n === 1) ack <= #(ACK) req;

   initial begin
      ack = 0; rst_n = 1; #1000 rst_n = 0; #50000 rst_n = 1;
      fork : f
         begin wait (n == N); disable f; end
         begin #(N * (200000 + 4*ACK)); disable f; end
      join
      if (N > 258 && div_n != 256) begin
         bad = bad + 1; $display("req divider: %0d results per period", div_n);
      end
      #20000; // let the last compare finish
      if (uio[3] !== (POKE != 0)) begin
         bad = bad + 1; $display("on-chip checker says %b", uio[3]);
      end
      if (bad != 0) $display("on-chip error flag: %b", uio[3]);
      if (n >= N && bad == 0) begin
        $write("PASS ack=%0dps: %0d outputs, %.2f ns each", ACK, n, (last-t0)/1000.0/(n-1));
        if (FREE != 0) $write(", divider period %.3f us", div_t/1.0e6);
        $write("\n");
      end
      else
        $display("FAIL ack=%0dps: %0d of %0d outputs, %0d bad", ACK, n, N, bad);
      $finish;
   end
endmodule
