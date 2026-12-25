## How it works

This is a continuation of failed
([tt08-maxbw](https://github.com/tommythorn/tt08-maxbw)) (name
couldn't be changed unfortunately), fixing several fundamental issues,
use proper timing analysis and SPICE simulation.  It
implements four variants to compare: the original textbook four-phase
bundled data, MOUSETRAP, Click, and a synchronous baseline.

Every bundled-data discipline rests on a *matched delay*: a delay line
that is guaranteed longer than the data path it shadows, across every
process, voltage and temperature corner. tt08-maxbw failed in part
because that delay was never characterized or checked (it was guess
guessed as I ran out of time).  This time around, I characterized the
delay cell.

### The multiplier

Emits `x*(x+1) mod 256` for x = 0, 1, 2, ... using a four-phase bundled-data
handshake: a loop of latch stages doing two shift-and-add steps per trip,
fed by a self-timed counter. Data is stable from before `req` rises until `ack`
falls.

Two things were wrong in tt08-maxbw:

1. **It deadlocked, whatever the delays.** When a product is ready, the fork
   that offers it to the pins also releases the next input. That input reached
   the merge while the merge was still finishing the previous handshake, waiting
   on the external `ack`; the merge acknowledged it without ever forwarding it.
   In simulation the tt08 RTL runs forever with `ack` tied to `req`, and hangs
   after one result once `ack` takes some 20 gate delays. The merge now admits a
   request only while its output is idle.
2. **Its delays were never checked.** They are now, see below.

### The variants

The same multiplier exists four times, one running at a time while the rest are
held in reset. Every variant does the same work per trip around its loop (two
shift-and-add steps, or output and reload when b is 0) and takes the same number
of trips.

| variant | storage in the loop | control |
|---|---|---|
| four-phase | four latch stages | C-elements, return-to-zero delay lines |
| MOUSETRAP | two latch stages | an XOR/XNOR pair opens and shuts the stages |
| Click | one flop stage | flops clocked by a pulse the token makes on arrival |
| synchronous | one flop stage | a ring oscillator with fifteen speeds |

The last three signal in two phases: `req` *toggles* once per result, and the
sender may continue once `ack` has followed.

| after layout, no variation | ff | tt | ss | cell area |
|---|---|---|---|---|
| four-phase, ns per result | 19.8 | 30.0 | 48.8 | 7360 um2 |
| MOUSETRAP | 10.2 | 15.5 | 24.8 | 4940 |
| Click | 8.1 | 12.3 | 19.8 | 4770 |
| synchronous, tune 7 | 6.6 | 10.2 | 16.5 | 4770 |

Tune 7 is the fastest setting that meets timing at every corner with the variation
allowed for. It has about 50 ps to spare where Click has 400, which is most of the
difference between them. An on-chip ring tracks conditions just as a matched delay does. A
fixed clock could not: it would need the 3.2 ns period of the slow corner always,
some 15 ns per result even on a fast chip.

Nothing was optimised for speed; all datapaths come out of synthesis the same way.

### Timing

`sta/check.py` (four-phase) and `sta/loops.py` (the others) check every matched delay against the path it shadows, within
each corner, on the routed netlist with extracted wires: data before latch
opening, demux control and output data before request, latch closed before its
data changes, and every delay line empty before it is used again. It refuses to
pass if a constraint matches nothing. It allows for a 15% on-die difference
between the two sides of each race (derates of 0.93/1.07); all checks still hold
at 0.90/1.10.

That allowance is measured, not assumed. Racing the three tightest stages of the
routed netlist in ngspice (`sta/spice.py`) shows data slowing up to 7.0% more than
the matched request, relative to liberty, plus a mismatch sigma of up to 1.7%.

### Ring oscillator

A ring oscillator of three `inv_1` + `dlygate4sd1_1` pairs — six stages,
three inversions:

```
q3d -> inv1 -> q1 -> dly1 -> q1d -> inv2 -> q2
                              -> dly2 -> q2d -> inv3 -> q3 -> dly3 -> q3d
```

The cells are instantiated directly, and marked `(* keep *)`.

### Pinout

- `ui[0]` — ack
- `ui[1]`, `ui[2]` — inputs of the two test C-elements
- `uo[0]` — req
- `ui[5:4]` — variant: 0 four-phase, 1 MOUSETRAP, 2 Click, 3 synchronous
- `ui[2]`, `uio[2]`, `ui[7:6]` — tune, the clock of the synchronous variant: 0 is the `clk`
  pin, 1 (fastest) to 15 (slowest) an on-chip ring
- `ui[3]` — free-run: ties ack to req on chip (`ui[0]` is then ignored)
- `uo[7:1]`, `uio[0]` — result, bits 0-7
- `uio[1]` — result rate: one period is 256 results
- `uio[3]` — error: some result since reset was wrong, missing or repeated
- `uio[4]` — ring oscillator divided by 1024
- `uio[5]`, `uio[6]` — test C-elements, resetting to 0 and 1
- `uio[7]` — XOR reduction of all inputs, as a pin connectivity self-test

## Measurements

All numbers below are pre-layout ngspice, PSP 103.6 models, no
parasitics. The three corners set process, supply and temperature
together, matching the liberty characterization points.

### Ring periods

| ring | ff 1.32 V −40 °C | tt 1.20 V 25 °C | ss 1.08 V 125 °C |
|---|---|---|---|
| 1 inv + 1 dly | 187.72 ps | 286.29 ps | 457.70 ps |
| 1 inv + 2 dly | 341.07 ps | 520.32 ps | 832.59 ps |
| 3 × (inv + dly) — this design | 564.23 ps | **860.00 ps** | 1374.72 ps |

The 3-pair ring is 3.004 times the 1-pair ring at every corner, so
`f = 1/(2·N·td)` holds and the oscillator is comfortably in the
large-signal regime at both lengths. The constant 0.4% excess is fixed
loop overhead.

### Delay cell

Taking the difference between the one- and two-dlygate rings isolates
one `dlygate4sd1_1` driving another (the 1.48 fF load a delay chain
actually sees), cancelling the inverter and the loop overhead:

| | ff | tt | ss | ss/ff |
|---|---|---|---|---|
| `dlygate4sd1_1` chain delay | 76.67 ps | **117.02 ps** | 187.44 ps | 2.445 |

For reference, the same quantity computed from the liberty NLDM tables
is 85.71 / 126.38 / 201.85 ps, ss/ff = 2.355. SPICE is 7–11% faster,
and the residual grows toward ff, so **the characterized liberty data
compresses the corner window by roughly 4%** relative to the
transistor models. For matched-delay design that is relevant:
liberty-driven STA reports a narrower ff/ss spread than the devices
actually have.

### Process versus environment

Running the corners with process varied but supply and temperature
held at nominal separates the two contributions:

| | ss/ff |
|---|---|
| process only, 1.2 V 27 °C | 1.540 |
| full PVT | 2.436 |
| ⇒ voltage and temperature | 1.582 |

Process and environment contribute almost equally. This bounds what
delay-insensitive logic can buy: NCL is immune to all of it by
construction, but a bundled-data design whose delay line tracks its
data path is also immune to the global part; what actually breaks
matched delays is *differential* variation (different cell families
scaling differently, local mismatch, layout asymmetry), which no
corner file describes.

## How to test

`uio[7]` first: toggle any input and watch it change. That confirms the
I/O path before trusting anything else on the tile.

Then the C-elements: `uio[5]` and `uio[6]` follow `ui[1]` and `ui[2]` when those
agree and hold when they differ.

Then the multiplier. Hold `rst_n` low, then release it with `ack` low. `req` rises
with the first result (0); raise `ack`, wait for `req` to fall, lower `ack`, and
the next one follows: 0, 2, 6, 12, 20, ... Any `ack` speed works.

That is the four-phase variant. The others toggle `req` once per result; answer by
making `ack` equal to `req`. Change the select, tune and free-run inputs only during
reset.

For the real speed, set `ui[3]` during reset. The multiplier then acknowledges
itself on chip, with no pads in the loop, and one period of `uio[1]` is 256 results.
Results take varying time, but x repeats every 256 of them, so this output is
strictly periodic.

Results then come too fast to read, so the chip checks them: `uio[3]` goes high at the
first bad one and stays high until reset. Believe a speed only while it is low. To see
that the flag works, hold `ui[1]` high from reset on: it must then go high at once.
Otherwise keep `ui[1]` low. The flag works with an external `ack` too.

| expected `uio[1]` period, us | ff 1.32 V -40 C | tt 1.20 V 25 C | ss 1.08 V 125 C |
|---|---|---|---|
| four-phase | 5.3 | 8.0 | 13.0 |
| MOUSETRAP | 2.7 | 4.1 | 6.6 |
| Click | 2.2 | 3.3 | 5.2 |
| synchronous, tune 7 | 1.8 | 2.7 | 4.4 |

For the synchronous variant, step the tune from 15 down, with a reset each time, until
`uio[3]` goes high (in simulation, somewhere from 4 down to 1). That brackets how fast this chip could really be clocked; Click's speed next to it is what
its matched delay, with its safety margin, achieves unaided.

`uio[4]` is a separate ring oscillator divided by 1024: 1.55, 1.02 and 0.64 MHz at
the same corners in SPICE.

## External hardware

Well, an oscilloscope and/or a frequency counter might be handy.
