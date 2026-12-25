// Behavioural stand-ins for the PDK cells src/ instantiates, each instance
// with its own random delay.  The PDK models are zero-delay, which makes every
// C-element and ring a zero-delay loop.
//
// This checks the *handshake logic* against arbitrary gate delays.  It says
// nothing about matched delays: delay cells are made generously slow, and
// behavioural datapath takes no time at all.  For those see sta/.
`timescale 1ps/1ps
`default_nettype none
`define DLY integer d; initial d = `LO + $urandom_range(`HI - `LO);
`ifndef LO
 `define LO 40
 `define HI 90
`endif
module sg13cmos5l_inv_1(output reg Y, input wire A);  `DLY always @(A) Y <= #(d) ~A; endmodule
module sg13cmos5l_inv_2(output reg Y, input wire A);  `DLY always @(A) Y <= #(d) ~A; endmodule
module sg13cmos5l_buf_4(output reg X, input wire A);  `DLY always @(A) X <= #(d) A; endmodule
module sg13cmos5l_buf_2(output reg X, input wire A);  `DLY always @(A) X <= #(d) A; endmodule
module sg13cmos5l_dlygate4sd1_1(output reg X, input wire A); `DLY always @(A) X <= #(5*d) A; endmodule
module sg13cmos5l_or2_1(output reg X, input wire A, B);   `DLY always @(A or B) X <= #(d) A | B; endmodule
module sg13cmos5l_and2_1(output reg X, input wire A, B);  `DLY always @(A or B) X <= #(d) A & B; endmodule
module sg13cmos5l_nor2_1(output reg Y, input wire A, B);  `DLY always @(A or B) Y <= #(d) ~(A | B); endmodule
module sg13cmos5l_nor2b_1(output reg Y, input wire A, B_N);  `DLY always @(A or B_N) Y <= #(d) ~A & B_N; endmodule
module sg13cmos5l_nand2b_1(output reg Y, input wire A_N, B); `DLY always @(A_N or B) Y <= #(d) A_N | ~B; endmodule
module sg13cmos5l_a22oi_1(output reg Y, input wire A1, A2, B1, B2);
   `DLY always @(A1 or A2 or B1 or B2) Y <= #(d) ~((A1 & A2) | (B1 & B2));
endmodule
module sg13cmos5l_mux2_1(output reg X, input wire A0, A1, S);
   `DLY always @(A0 or A1 or S) X <= #(d) S ? A1 : A0;
endmodule
module sg13cmos5l_dlhq_1(output reg Q, input wire D, GATE);
   `DLY always @(D or GATE) if (GATE !== 0) Q <= #(2*d) GATE ? D : 1'bx;
endmodule
module sg13cmos5l_dlhrq_1(output reg Q, input wire D, GATE, RESET_B);
   `DLY always @(D or GATE or RESET_B)
     if (RESET_B === 0) Q <= #(d) 1'b0; else if (GATE !== 0) Q <= #(2*d) GATE ? D : 1'bx;
endmodule
module sg13cmos5l_buf_1(output reg X, input wire A);  `DLY always @(A) X <= #(d) A; endmodule
module sg13cmos5l_dfrbp_1(output reg Q, output reg Q_N, input wire CLK, D, RESET_B);
   `DLY always @(posedge CLK or negedge RESET_B)
     if (!RESET_B) begin Q <= #(d) 0; Q_N <= #(d) 1; end
     else          begin Q <= #(d) D; Q_N <= #(d) ~D; end
endmodule
module sg13cmos5l_xor2_1(output reg X, input wire A, B);  `DLY always @(A or B) X <= #(d) A ^ B; endmodule
module sg13cmos5l_xnor2_1(output reg Y, input wire A, B); `DLY always @(A or B) Y <= #(d) ~(A ^ B); endmodule
module sg13cmos5l_nand2_1(output reg Y, input wire A, B); `DLY always @(A or B) Y <= #(d) ~(A & B); endmodule
module sg13cmos5l_and3_1(output reg X, input wire A, B, C); `DLY always @(A or B or C) X <= #(d) A & B & C; endmodule
module sg13cmos5l_mux4_1(output reg X, input wire A0, A1, A2, A3, S0, S1);
   `DLY always @(A0 or A1 or A2 or A3 or S0 or S1) X <= #(d) S1 ? (S0 ? A3 : A2) : (S0 ? A1 : A0);
endmodule
module sg13cmos5l_dfrbpq_1(output reg Q, input wire CLK, D, RESET_B);
   `DLY always @(posedge CLK or negedge RESET_B) if (!RESET_B) Q <= #(3*d) 0; else Q <= #(3*d) D; // about right against a buffer
endmodule
module sg13cmos5l_lgcp_1(output reg GCLK, input wire CLK, GATE);
   `DLY reg l; always @(CLK or GATE) if (!CLK) l = GATE;
   always @(CLK or l) GCLK <= #(d) CLK & l;
endmodule
