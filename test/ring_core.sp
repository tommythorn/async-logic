* sg13cmos5l ring oscillator, pre-layout
.include sg13cmos5l_stdcell.spice
Vdd vdd 0 {supply}

* q3d -> inv1 -> q1 -> dly1 -> q1d -> inv2 -> q2 -> dly2 -> q2d -> inv3 -> q3 -> dly3 -> q3d
Xinv1 q1  q3d vdd 0 sg13cmos5l_inv_1
Xdly1 q1d q1  vdd 0 sg13cmos5l_dlygate4sd1_1
Xinv2 q2  q1d vdd 0 sg13cmos5l_inv_1
Xdly2 q2d q2  vdd 0 sg13cmos5l_dlygate4sd1_1
Xinv3 q3  q2d vdd 0 sg13cmos5l_inv_1
Xdly3 q3d q3  vdd 0 sg13cmos5l_dlygate4sd1_1

.ic v(q1)=0

.control
tran 0.2p 100n 0 0.5p
meas tran t1 when v(q3d)=0.5 rise=5
meas tran t2 when v(q3d)=0.5 rise=35
let period = (t2-t1)/30
print period
.endc
