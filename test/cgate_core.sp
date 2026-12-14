* C-element hazard and reset tests (core; include from a corner wrapper)
*
* Verifies the resettable C-gates in src/project.v:
*   cgate0 = or2 + a22oi + nor2     (reset forces q=0)
*   cgate1 = or2 + a22oi + nand2b   (reset forces q=1)
*
* A C-element must change only when BOTH inputs agree. The tests below
* hold one input and check that q does not move until the other follows.
* Pass criterion: hold0 ~ 0 V and hold1 ~ supply, at every skew.

.include sg13cmos5l_stdcell.spice

*----------------------------------------------------------------------
* Parameters
*----------------------------------------------------------------------
.param tedge=20p          ; input edge rate
.param t0=4n              ; first input transition
.param pw=6n              ; duration of the first phase
.param skew=100p          ; a-to-b arrival skew        (swept below)
.param dt=-3n             ; reset release, relative to t0 (swept below)
.param trst={t0+dt}

* bridge .param values into the .control namespace, where they are invisible
.csparam vth={supply/2}
.csparam ctrst={trst}

*----------------------------------------------------------------------
* Supply and stimulus
*----------------------------------------------------------------------
Vdd vdd 0 {supply}

* reset starts asserted (high), releases at trst
Vrst rst 0 PULSE({supply} 0 {trst} {tedge} {tedge} 500n 1000n)

* cgate0 (init 0): inputs idle low  -- rise, then fall
Va0 a0 0 PULSE(0 {supply} {t0}      {tedge} {tedge} {pw} 500n)
Vb0 b0 0 PULSE(0 {supply} {t0+skew} {tedge} {tedge} {pw} 500n)

* cgate1 (init 1): inputs idle high -- fall, then rise
Va1 a1 0 PULSE({supply} 0 {t0}      {tedge} {tedge} {pw} 500n)
Vb1 b1 0 PULSE({supply} 0 {t0+skew} {tedge} {tedge} {pw} 500n)

*----------------------------------------------------------------------
* Devices under test
*----------------------------------------------------------------------
Xg0 q0 a0 b0 rst vdd 0 cgate0
Xg1 q1 a1 b1 rst vdd 0 cgate1

*----------------------------------------------------------------------
* Subcircuits -- pin order follows the .subckt headers in the cell library
*   or2_1    X A B        a22oi_1  Y A1 A2 B1 B2
*   nor2_1   Y A B        nand2b_1 Y A_N B
*----------------------------------------------------------------------
.subckt cgate0 q a b reset vdd vss
Xor2    t  a b      vdd vss sg13cmos5l_or2_1
Xa22oi  yn a b q t  vdd vss sg13cmos5l_a22oi_1
Xnor2   q  yn reset vdd vss sg13cmos5l_nor2_1
.ends

.subckt cgate1 q a b reset vdd vss
Xor2    t  a b      vdd vss sg13cmos5l_or2_1
Xa22oi  yn a b q t  vdd vss sg13cmos5l_a22oi_1
Xnand2b q  reset yn vdd vss sg13cmos5l_nand2b_1
.ends

*----------------------------------------------------------------------
* Tests
*----------------------------------------------------------------------
.control

echo ""
echo "=== test 1: input skew, reset released well beforehand ==="
echo "    hold0 should be ~0, hold1 should be ~supply"
echo ""

foreach s 20e-12 50e-12 100e-12 200e-12 500e-12 1e-9
  alterparam skew=$s
  alterparam dt=-3n
  reset
  tran 1p 20n

  * locate the input crossings, so the windows need no arithmetic
  meas tran ta0r when v(a0)=$&vth rise=1
  meas tran tb0r when v(b0)=$&vth rise=1
  meas tran ta0f when v(a0)=$&vth fall=1
  meas tran tb0f when v(b0)=$&vth fall=1
  meas tran ta1f when v(a1)=$&vth fall=1
  meas tran tb1f when v(b1)=$&vth fall=1
  meas tran ta1r when v(a1)=$&vth rise=1
  meas tran tb1r when v(b1)=$&vth rise=1

  * q must not move while only one input has changed
  meas tran g0_hold0 MAX v(q0) from=$&ta0r to=$&tb0r
  meas tran g0_hold1 MIN v(q0) from=$&ta0f to=$&tb0f
  meas tran g1_hold1 MIN v(q1) from=$&ta1f to=$&tb1f
  meas tran g1_hold0 MAX v(q1) from=$&ta1r to=$&tb1r

  * and must switch once both agree
  meas tran g0_set FIND v(q0) AT=$&tb0f
  meas tran g1_clr FIND v(q1) AT=$&tb1r

  * propagation delay, for the polarity-symmetry check
  meas tran g0_tpdr TRIG v(b0) VAL=$&vth RISE=1 TARG v(q0) VAL=$&vth RISE=1
  meas tran g0_tpdf TRIG v(b0) VAL=$&vth FALL=1 TARG v(q0) VAL=$&vth FALL=1
  meas tran g1_tpdf TRIG v(b1) VAL=$&vth FALL=1 TARG v(q1) VAL=$&vth FALL=1
  meas tran g1_tpdr TRIG v(b1) VAL=$&vth RISE=1 TARG v(q1) VAL=$&vth RISE=1

  echo "skew=$s  g0: hold0=$&g0_hold0 hold1=$&g0_hold1 tpdr=$&g0_tpdr tpdf=$&g0_tpdf"
  echo "            g1: hold1=$&g1_hold1 hold0=$&g1_hold0 tpdr=$&g1_tpdr tpdf=$&g1_tpdf"
  echo ""
end

echo ""
echo "=== test 2: reset released during an input transition ==="
echo "    dt is the release time relative to the first input edge"
echo "    q must stay at its init value until both inputs agree"
echo ""

* skew is 1n here so the second input always arrives after reset release,
* keeping the measurement window the right way round for every dt
foreach d -200e-12 -50e-12 0 50e-12 200e-12
  alterparam skew=1n
  alterparam dt=$d
  reset
  tran 0.5p 20n

  meas tran tb0r when v(b0)=$&vth rise=1
  meas tran tb1f when v(b1)=$&vth fall=1

  * from reset release until the second input arrives
  meas tran g0_rst MAX v(q0) from=$&ctrst to=$&tb0r
  meas tran g1_rst MIN v(q1) from=$&ctrst to=$&tb1f

  echo "dt=$d  g0_rst=$&g0_rst  g1_rst=$&g1_rst"
end

echo ""
echo "=== waveforms for the nominal case ==="
alterparam skew=100p
alterparam dt=-3n
reset
tran 0.5p 20n
write cgate.raw v(rst) v(a0) v(b0) v(q0) v(a1) v(b1) v(q1)
echo "wrote cgate.raw"
echo ""

.endc
