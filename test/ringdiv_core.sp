* Ring oscillator and the first divider stages (core; include from a corner wrapper)
*
* Question: does the first flop still divide by two at the ring's full speed?
* Pass criterion: r1, r2 and r3 (period ratios to the ring) are 2, 4 and 8.
.include sg13cmos5l_stdcell.spice
Vdd vdd 0 {supply}
Vrst reset_b 0 PWL(0 0 2n 0 2.02n {supply})

Xinv1 q1  q3d vdd 0 sg13cmos5l_inv_1
Xdly1 q1d q1  vdd 0 sg13cmos5l_dlygate4sd1_1
Xinv2 q2  q1d vdd 0 sg13cmos5l_inv_1
Xdly2 q2d q2  vdd 0 sg13cmos5l_dlygate4sd1_1
Xinv3 q3  q2d vdd 0 sg13cmos5l_inv_1
Xdly3 q3d q3  vdd 0 sg13cmos5l_dlygate4sd1_1

Xinb c0 q3d vdd 0 sg13cmos5l_buf_1
Xff0 c1 n1 c0 n1 reset_b vdd 0 sg13cmos5l_dfrbp_1
Xff1 c2 n2 c1 n2 reset_b vdd 0 sg13cmos5l_dfrbp_1
Xff2 c3 n3 c2 n3 reset_b vdd 0 sg13cmos5l_dfrbp_1

* Extracted wire capacitance, one routed layout
Cq1 q1 0 1.34f
Cq1d q1d 0 1.61f
Cq2 q2 0 1.93f
Cq2d q2d 0 1.33f
Cq3 q3 0 1.17f
Cq3d q3d 0 0.9f
Cc0 c0 0 1.19f
Cc1 c1 0 2.28f
Cn1 n1 0 1.02f
Cc2 c2 0 0.93f
Cn2 n2 0 1.07f
Cc3 c3 0 0.78f
Cn3 n3 0 1.48f

.ic v(q1)=0
.csparam vth={supply/2}

.control
save v(q3d) v(c1) v(c2) v(c3)
tran 1p 45n 0 1p
meas tran t1 when v(q3d)=$&vth rise=9
meas tran t2 when v(q3d)=$&vth rise=25
meas tran a1 when v(c1)=$&vth rise=2
meas tran b1 when v(c1)=$&vth rise=6
meas tran a2 when v(c2)=$&vth rise=1
meas tran b2 when v(c2)=$&vth rise=3
meas tran a3 when v(c3)=$&vth rise=1
meas tran b3 when v(c3)=$&vth rise=2
let ring_ps = (t2-t1)/16*1e12
let r1 = (b1-a1)/4*1e12/ring_ps
let r2 = (b2-a2)/2*1e12/ring_ps
let r3 = (b3-a3)*1e12/ring_ps
print ring_ps r1 r2 r3
quit
.endc
