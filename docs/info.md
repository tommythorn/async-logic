## How it works

This is a continuation of failed
([tt08-maxbw](https://github.com/tommythorn/tt08-maxbw)) (name
couldn't be changed unfortunately), fixing several fundamental issues,
use proper timing analysis and SPICE simulation.  The stretch goal is
to implement four variants and compare them: the original textbook
four-phase bundled data, MOUSETRAP, Click, and NCL (giving us
delay-insensitive control).

Every bundled-data discipline rests on a *matched delay*: a delay line
that is guaranteed longer than the data path it shadows, across every
process, voltage and temperature corner. tt08-maxbw failed in part
because that delay was never characterized or checked (it was guess
guessed as I ran out of time).  This time around, I characterized the
delay cell.

### Circuit

A ring oscillator of three `inv_1` + `dlygate4sd1_1` pairs — six stages,
three inversions:

```
q3d -> inv1 -> q1 -> dly1 -> q1d -> inv2 -> q2
                              -> dly2 -> q2d -> inv3 -> q3 -> dly3 -> q3d
```

The cells are instantiated directly, and marked `(* keep *)`.

### Pinout

- `uo[0]` — ring oscillator output
- `uo[1]` — XOR reduction of all inputs, as a pin connectivity self-test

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

`uo[1]` first: toggle any input and watch it change. That confirms the
I/O path before trusting anything else on the tile.

Then measure the frequency on `uo[0]`. The expected on-chip frequency at
nominal is **1.16 GHz**.

That is almost certainly too fast to observe at the pin. The output mux
chain, pad and bond wire were not modelled here, and will attenuate a
1 GHz square wave severely — this design taps a ring node directly, which
also loads one stage asymmetrically. Treat whatever appears on the pin as
qualitative evidence that the ring is running, not as a measurement.

A ripple divider between the ring and the pad is the fix, and is the main
change planned for the next revision.

## External hardware

Well, an oscilloscope and/or a frequency counter might be handy.
