#!/usr/bin/env python3
"""Relative-timing signoff for the four-phase bundled-data design.

    sta/check.py NETLIST [--spef CORNER=FILE ...] [-v]

There is no clock, so an ordinary STA run says nothing about this chip.  What
must hold are *relative* conditions: of two paths leaving the same event, one
has to win.  Both are on one die at one instant, so they are compared within a
corner, never across corners; on-die variation is the --early/--late derate.

  bundle  data is stable at every latch D before that latch opens
  cond    the demux control is stable before the demux request
  out     the result pins are stable before the req pin
  hold    a latch has closed before its sender can change the data
  rtz     a delay line is empty before its next request can start

Each condition launches from one C-element output, with only the arcs that
take part.  Arcs are removed by swapping in liberty cells that lack them, NOT
by set_disable_timing: OpenSTA (3.1) breaks loops while levelizing, before it
looks at SDC, so with feedback in the graph it cuts arcs of its own choosing
no matter what has been disabled.

Nothing may pass vacuously.  A name that matches nothing, a pin with no
arrival, a remaining loop, or a latch, data source, delay-line tap or
C-element that no check covers is an error, not a pass.
"""
import argparse, concurrent.futures, os, re, subprocess, sys, tempfile
from collections import defaultdict

LIB = "sg13cmos5l_"
# On-die variation.  Measured with spice.py on the routed design: data slows up to
# 7.0% more than the request does relative to liberty, and device mismatch adds a
# sigma of up to 1.7%.  7% + 3 sigma is 12.1%; LATE/EARLY allows 15%.
EARLY, LATE = 0.93, 1.07
TOP = "tt_um_tommythorn_async_logic"
T = "tokenflow_inst."
CORNERS = {"ff": "fast_1p32V_m40C", "tt": "typ_1p20V_25C", "ss": "slow_1p08V_125C"}
HALF = 500.0  # ns; the launch "clock" is only a pair of far-apart edges

# ---- The conditions ----------------------------------------------------------
# Stages are named by instance.  `via` lists C-elements between sender and
# receiver.  The senders listed here are compared with the netlist.
BUNDLE = {  # receiver: {sender: via}
    "ii1": {"ii3": []},
    "ii2": {"ii1": []},
    "ii3": {"ii2": []},
    "i3":  {"ii3": ["i1", "i2.cgy"],
            "i78": ["i2.cgx"],
            # The mux select leaves the request path only here.  Checked from
            # any earlier, the shared part would be derated against itself.
            "i2.cgx": ["i2.cgs"],
            "i2.cgy": ["i2.cgs"]},
    "i6":  {"i3": []},
    "i8":  {"i6": []},
    "i78": {"i8": []},
}
HOLD = {  # receiver: C-elements through which its ack can disturb its data
    "ii1": ["ii4", "ii3"],
    "ii2": ["ii1"],
    "ii3": ["ii2"],
    "i3":  ["i2.cgx", "i2.cgy", "i2.cgs", "i2.cgxa", "i2.cgya", "ii4", "ii3", "i78"],
    "i6":  ["i3"],
    "i8":  ["i6"],
    "i78": ["i8"],
}
# Delay line: the event that empties it, then everything its next request has to
# wait for.  Each wait is (C-elements passed, delay lines passed, pins where it
# arrives); ALL of them must happen, so the request is no earlier than the latest.
#   - the receiver must drop its ack
#   - the sender must fire again, and get through its own delay line
CE_ACK, CE_REQ = "A2", "A1"   # cg inputs: b = !y.ack, a = x.req
RTZ = {
    "ii1.d0": (("ce", "ii1"), [(["ii2"], [], [("ii1", CE_ACK)]),
                               (["ii4", "ii3"], ["ii3.d0"], [("ii1", CE_REQ)])]),
    "ii2.d0": (("ce", "ii2"), [(["ii3"], [], [("ii2", CE_ACK)]),
                               (["ii1"], ["ii1.d0"], [("ii2", CE_REQ)])]),
    "ii3.d0": (("ce", "ii3"), [(["ii1", "ii4"], [], [("ii3", CE_ACK)]),
                               (["ii2"], ["ii2.d0"], [("ii3", CE_REQ)])]),
    "i3.d0":  (("ce", "i3"),  [(["i6", "i9", "i10"], [], [("i3", CE_ACK)]),
                               (["i2.cgx", "i2.cgy"], ["i2.d0"], [("i3", CE_REQ)])]),
    "i6.d0":  (("ce", "i6"),  [(["i8"], [], [("i6", CE_ACK)]),
                               (["i3"], ["i3.d0"], [("i6", CE_REQ)])]),
    "i8.d0":  (("ce", "i8"),  [(["i78"], [], [("i8", CE_ACK)]),
                               (["i6"], ["i6.d0"], [("i8", CE_REQ)])]),
    "i78.d0": (("ce", "i78"), [(["i2.cgx", "i2.cgxa"], [], [("i78", CE_ACK)]),
                               (["i8"], ["i8.d0"], [("i78", CE_REQ)])]),
    "i2.d0":  (("pin", "i2.oreq", "X"), [(["i3"], [], [("i2.cgx", CE_ACK), ("i2.cgy", CE_ACK)])]),
    "dout":   (("pin", "i5.yreq", "Y"), [(["i10", "i9", "i3"], ["i3.d0"], [("i5.yreq", "B_N")])]),
}
# Dataless C-elements, speed-independent by construction
UNTIMED = ["i11"]

errors = []
def fail(msg): errors.append(msg)

# ---- Netlist -----------------------------------------------------------------
class Netlist:
    def __init__(self, path):
        self.text = open(path).read()
        text = re.sub(r"//[^\n]*|/\*.*?\*/|\(\*.*?\*\)", "", self.text, flags=re.S)
        alias = {}
        def norm(s): return re.sub(r"\s+", "", s).lstrip("\\")
        for a, b in re.findall(r"\bassign\s+(.*?)\s*=\s*(.*?);", text, re.S):
            alias[norm(a)] = norm(b)
        def net(s):
            s = norm(s)
            while s in alias: s = alias[s]
            return s
        self.net = net
        self.ref, self.con = {}, {}
        for ref, name, body in re.findall(
                r"\b(%s\w+)\s+(\\\S+\s+|\w+\s*)\((.*?)\)\s*;" % LIB, text, re.S):
            n = norm(name)
            self.ref[n] = ref[len(LIB):]
            self.con[n] = {p: net(v) for p, v in re.findall(r"\.(\w+)\s*\(([^()]*)\)", body)}
        self.driver = {c[p]: i for i, c in self.con.items() for p in ("X", "Y", "Q", "Q_N", "GCLK", "L_HI", "L_LO") if p in c}
        self.latches = sorted(i for i, r in self.ref.items() if r.startswith("dlh"))
        self.rtz = sorted(i for i in self.ref if i.endswith(".rtz"))
        self.nack = sorted(i for i in self.ref if i.endswith(".nack"))
        self.ces = sorted(i[:-3] for i, r in self.ref.items() if i.endswith(".i1") and r.startswith("a22oi"))
        for c in self.ces:
            if c + ".i2" not in self.ref: fail(f"C-element {c} has no output gate")

    def ce(self, s):
        b = T + s + (".g.c" if ".cg" in s else ".cg.g.c")
        if b not in self.ces: raise SystemExit(f"ERROR: no C-element {b}")
        return b
    def inst(self, i):
        if i not in self.ref: raise SystemExit(f"ERROR: no instance {i}")
        return i
    def stage(self, s):
        r = [l for l in self.latches if l.startswith(T + s + ".dp.")]
        if not r: raise SystemExit(f"ERROR: stage {s} has no latches")
        return r
    def sources(self, inst, pin):
        """Latches and C-elements that combinationally drive a pin."""
        seen, todo, out = set(), [self.con[inst][pin]], set()
        while todo:
            n = todo.pop()
            if n in seen: continue
            seen.add(n)
            d = self.driver.get(n)
            if d is None:
                if not re.match(r"\d+'", n): out.add("net:" + n)
            elif d in self.latches or (d.endswith(".i2") and d[:-3] in self.ces): out.add(d)
            else: todo += [v for p, v in self.con[d].items() if p not in ("X", "Y", "Q", "Q_N", "GCLK", "L_HI", "L_LO")]
        return out

# ---- Liberty with arcs removed -----------------------------------------------
VARIANTS = {"a22oi": ["B1"], "nor2": ["A"], "nand2b": ["B"], "and2": ["A", "B", "ALL"],
            "inv": ["A"], "nor2b": ["A", "ALL"], "nand2": ["B"]}
def close(s, i):
    """Index just past the } matching the { at s[i]."""
    d = 0
    for m in re.compile(r"[{}]").finditer(s, i):
        d += 1 if m.group() == "{" else -1
        if d == 0: return m.end()
    raise ValueError("unbalanced liberty")
def cut_liberty(src, dst):
    s = open(src).read()
    extra, made = [], set()
    for m in re.finditer(r"\n\s*cell\s*\(\s*\"?%s(\w+?)(_\d+)\"?\s*\)\s*{" % LIB, s):
        base, size = m.group(1), m.group(2)
        for pin in VARIANTS.get(base, []):
            body = s[m.start():close(s, m.end() - 1)]
            out, i = [], 0
            for t in re.finditer(r"timing\s*\(\s*\)\s*{", body):
                if t.start() < i: continue
                e = close(body, t.end() - 1)
                if re.search(r'related_pin\s*:\s*"%s"' % (r"\w+" if pin == "ALL" else pin), body[t.start():e]):
                    out.append(body[i:t.start()]); i = e
            out.append(body[i:])
            if len(out) < 2: raise SystemExit(f"ERROR: {base}{size} has no arc from {pin}")
            new = "".join(out)
            name = f"{base}{size}"
            new = new.replace(f"{LIB}{name}", f"{LIB}{name}_no{pin}", 1)
            extra.append(new); made.add((name, pin))
    end = s.rindex("}")
    open(dst, "w").write(s[:end] + "".join(extra) + "\n}\n")
    return made

# ---- One launch --------------------------------------------------------------
def variant(nl, root_ces, mode, own=None, up=()):
    """Cells to swap: {instance: pin whose arc goes}.  Modes:
       fwd  requests travel, acks do not
       ack  acks travel, requests do not
       rtz  both, delay lines falling"""
    live = {nl.ce(s) for s in root_ces}
    cuts = {"inv1": "A", "sy.k_ro": "B"}  # the two rings
    for c in nl.ces:
        cuts[c + ".i1"] = "B1"
        if c not in live:
            cuts[c + ".i2"] = "B" if nl.ref[c + ".i2"].startswith("nand2b") else "A"
    # An AND rises with its LAST input and falls with its FIRST.  Left alone,
    # STA's early arrival takes the B shortcut and never sees the delay line.
    for r in nl.rtz: cuts[r] = "B"
    if mode == "rtz":  # own line falls, the senders' rise, the rest stay out of it
        for r in nl.rtz:
            d = r[len(T):].split(".s[")[0]
            cuts[r] = "A" if d == own else "B" if d in up else "ALL"
    if mode == "ack":  # nothing may leave a delay line
        for r in nl.rtz: cuts[r] = "ALL"
    if mode == "fwd":
        for n in nl.nack: cuts[n] = "A"
    # Likewise the demux; its control input is what `cond` checks
    cuts[T + "i5.yreq"] = "A"; cuts[T + "i5.zreq"] = "A"
    return cuts

def run(nl, a, corner, lib, cuts, root, pins, tag):
    """Launch from root=(inst,pin); return {pin: {(edge, rf): (min, max)}}"""
    def sub(m):
        name = re.sub(r"\s", "", m.group(2)).lstrip("\\")
        p = cuts.get(name)
        if p is None: return m.group(0)
        done.add(name)
        return f"{m.group(1)}_no{p} {m.group(2)}"
    done = set()
    text = re.sub(r"\b(%s\w+)\s+(\\\S+\s+|\w+\s*)(?=\()" % LIB, sub, nl.text)
    missing = set(cuts) - done
    if missing: raise SystemExit(f"ERROR: cannot cut {sorted(missing)[:3]}")
    v = os.path.join(a.tmp, f"{tag}.v")
    open(v, "w").write(text)
    esc = lambda i: re.sub(r"([\[\]])", r"\\\\\1", i)
    t = [f"read_liberty {lib}", f"read_verilog {v}", f"link_design {TOP}",
         "proc P {i p} { foreach c [get_cells *] { set n [string map {\\\\ {}} [get_full_name $c]]; set ::C($n) $c }; proc P {i p} {"
         " if {[catch {set c $::C($i)}]} { puts \"MISSING $i\"; exit 1 };"
         " set r [get_pins -of_objects $c -filter lib_pin_name==$p]; if {[llength $r]!=1} {puts \"MISSING $i/$p\"; exit 1}; return $r }; return [P $i $p] }"]
    if a.spef.get(corner): t.append(f"read_spef {a.spef[corner]}")
    # disable latch D->Q: bundle proves D is stable before GATE rises
    t += [f"foreach c [get_lib_cells */{LIB}dlh*] {{ set_disable_timing -from D -to Q $c }}",
          f"create_clock -name L -period {2*HALF} [P {{{root[0]}}} {root[1]}]",
          "set_propagated_clock [get_clocks L]",
          f"set_timing_derate -early {a.early}", f"set_timing_derate -late {a.late}",
          'puts "LOOPS"', "check_setup -loops -verbose", 'puts "ENDLOOPS"',
          # report_arrival alone does not search past latch outputs
          "worst_slack -max", "worst_slack -min"]
    for i, p in pins:
        obj = f"[get_ports {{{p}}}]" if i is None else f"[P {{{i}}} {p}]"
        t += [f'puts {{PIN {i} {p}}}', f"report_arrival -digits 4 {obj}"]
    f = os.path.join(a.tmp, f"{tag}.tcl")
    open(f, "w").write("\n".join(t) + "\nputs DONE\n")
    out = subprocess.run([a.sta, "-no_splash", "-no_init", "-exit", f], capture_output=True, text=True)
    out = out.stdout + out.stderr
    if "\nDONE" not in out or "MISSING" in out:
        raise SystemExit(f"ERROR: OpenSTA failed on {tag}:\n" + out[-2000:])
    loops = out.split("LOOPS\n", 1)[1].split("ENDLOOPS")[0]
    if loops.strip(): raise SystemExit(f"ERROR: loops remain in {tag}:\n{loops[:1500]}")
    res = {}
    for chunk in out.split("\nPIN ")[1:]:
        head, *lines = chunk.split("\n")
        i, p = head.split(" ")
        r = res[(None if i == "None" else i, p)] = {}
        for l in lines:
            m = re.match(r"\s*\(L ([\^v])\) r (\S+):(\S+) f (\S+):(\S+)", l)
            if not m: continue
            off = HALF if m.group(1) == "v" else 0
            for rf, lo, hi in (("r", m.group(2), m.group(3)), ("f", m.group(4), m.group(5))):
                try: lo, hi = float(lo), float(hi)
                except ValueError: continue
                if abs(lo) < 1e6 and abs(hi) < 1e6 and lo <= hi: r[(m.group(1), rf)] = (lo - off, hi - off)
    if a.verbose > 1: print(out)
    return res

def pick(res, pin, edge, rfs, mm):
    v = [res[pin][(edge, rf)][0 if mm is min else 1] for rf in rfs if (edge, rf) in res[pin]]
    return mm(v) if v else None

# ---- The checks --------------------------------------------------------------
def coverage(nl):
    used = set(BUNDLE) | set(UNTIMED)
    for d in BUNDLE.values():
        for s, via in d.items(): used |= {s, *via}
    for v in HOLD.values(): used |= set(v)
    for _, waits in RTZ.values():
        for v, _, _ in waits: used |= set(v)
    want = {nl.ce(s) for s in used} | {"cgate0_inst", "cgate1_inst"}
    for c in set(nl.ces) - want: fail(f"C-element {c} is in no check")
    covered = {l for s in BUNDLE for l in nl.stage(s)}
    for l in set(nl.latches) - covered:
        if not l.startswith("mt."): fail(f"latch {l} is in no check")
    for r in nl.rtz:
        if not any(r.startswith(T + d + ".s[") for d in RTZ): fail(f"delay line tap {r} is in no check")
    if set(BUNDLE) != set(HOLD): fail("BUNDLE and HOLD cover different stages")
    # What really drives each stage's data, against what the table claims
    for r, senders in BUNDLE.items():
        real = set()
        for l in nl.stage(r):
            for s in nl.sources(l, "D"):
                if s.startswith("net:"): fail(f"{l}/D depends on undriven {s[4:]}"); continue
                s = s[len(T):]
                real.add(s.split(".dp.")[0] if ".dp." in s else re.sub(r"(\.cg)?\.g\.c\.i2$", "", s))
        claimed = set(senders) | {v for via in senders.values() for v in via if v == "i2.cgs"}
        real_l = {x for x in real}; claimed_l = {x for x in claimed if x in ("i2.cgs",) or ".cg" not in x}
        if real_l != claimed_l: fail(f"stage {r}: data comes from {sorted(real_l)}, table says {sorted(claimed_l)}")

def jobs(nl):
    """Yield (kind, name, cuts, root, ref pins, dut pins, evaluate)"""
    q = lambda s: (nl.ce(s) + ".i2", "Y")
    const = lambda i, p: not nl.sources(i, p)
    for r, senders in BUNDLE.items():
        L = nl.stage(r)
        reached = set()
        for s, via in senders.items():
            pins = [(l, p) for l in L for p in ("GATE", "D")]
            def ev(res, L=L, r=r, s=s):
                for l in L:
                    g, d = pick(res, (l, "GATE"), "^", "r", min), pick(res, (l, "D"), "^", "rf", max)
                    if g is None: fail(f"bundle {s}->{r}: request never reaches {l}")
                    elif d is not None: yield l, g - d, g, d
            yield "bundle", f"{s} -> {r}", variant(nl, [s, r, *via], "fwd"), q(s), pins, ev
        def evh(res, L=L, r=r):
            for l in L:
                g, d = pick(res, (l, "GATE"), "v", "f", max), pick(res, (l, "D"), "v", "rf", min)
                if g is None: fail(f"hold {r}: {l} never closes")
                elif d is None:
                    if not const(l, "D"): fail(f"hold {r}: no path found to {l}/D")
                else: yield l, d - g, d, g
        yield "hold", r, variant(nl, [r, *HOLD[r]], "ack"), q(r), [(l, p) for l in L for p in ("GATE", "D")], evh

    y, z = T + "i5.yreq", T + "i5.zreq"
    def evc(res):
        for i, rq, c in ((y, "B_N", "A"), (z, "B", "A")):
            g, d = pick(res, (i, rq), "^", "r", min), pick(res, (i, c), "^", "rf", max)
            if g is None or d is None: fail(f"cond: no arrival at {i}")
            else: yield i, g - d, g, d
    yield "cond", "i3 -> demux", variant(nl, ["i3"], "fwd"), q("i3"), [(y, "A"), (y, "B_N"), (z, "A"), (z, "B")], evc

    data = [(None, f"uo_out[{i}]") for i in range(1, 8)] + [(None, "uio_out[0]")]
    def evo(res):
        g, n = pick(res, (None, "uo_out[0]"), "^", "r", min), 0
        if g is None: fail("out: request never reaches uo_out[0]"); return
        for p in data:
            d = pick(res, p, "^", "rf", max)
            if d is not None: n += 1; yield p[1], g - d - ARGS.out_margin, g, d
        if n < 8: fail(f"out: only {n} result pins have a path")
    yield "out", "i3 -> pins", variant(nl, ["i3"], "fwd"), q("i3"), [(None, "uo_out[0]")] + data, evo

    for d, (ev, waits) in RTZ.items():
        taps = [r for r in nl.rtz if r.startswith(T + d + ".s[")]
        if not taps: fail(f"no delay line {d}"); continue
        root = q(ev[1]) if ev[0] == "ce" else (nl.inst(T + ev[1]), ev[2])
        at = lambda b, p: (nl.inst(T + b), p) if p == "B_N" else (nl.ce(b) + ".i1", p)
        waits_at = [[at(*p) for p in pins] for _, _, pins in waits]
        def evr(res, taps=taps, waits_at=waits_at, d=d):
            nxt = []
            for pins in waits_at:
                t = [pick(res, p, "v", "r", min) for p in pins]
                if None in t: fail(f"rtz {d}: next request never arrives"); return
                nxt.append(min(t))
            for r in taps:
                e = pick(res, (r, "A"), "v", "f", max)
                if e is None: fail(f"rtz {d}: {r} never empties")
                else: yield r, max(nxt) - e, max(nxt), e
        # The launching C-element itself stays cut: we stop at its inputs
        cuts = variant(nl, sum((v for v, _, _ in waits), []), "rtz", d, sum((u for _, u, _ in waits), []))
        if ev[0] == "pin" and ev[1] == "i5.yreq": cuts[T + ev[1]] = "ALL"
        yield "rtz", d, cuts, root, [(r, "A") for r in taps] + sum(waits_at, []), evr

def main():
    global ARGS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("netlist")
    ap.add_argument("--early", type=float, default=EARLY)
    ap.add_argument("--late", type=float, default=LATE)
    ap.add_argument("--out-margin", type=float, default=0.3, help="ns of skew allowed beyond our pins")
    ap.add_argument("--guard", type=float, default=0.0, help="slack demanded of bundle/cond/out, ns; before layout, stands in for wires")
    ap.add_argument("--spef", action="append", default=[], metavar="CORNER=FILE")
    ap.add_argument("--sta", default=os.environ.get("STA", "sta"))
    ap.add_argument("-v", "--verbose", action="count", default=0)
    a = ARGS = ap.parse_args()
    a.spef = dict(s.split("=", 1) for s in a.spef)
    if a.spef and set(a.spef) != set(CORNERS): raise SystemExit("ERROR: give --spef for all of " + " ".join(CORNERS))
    lib = os.path.join(os.environ["PDK_ROOT"], "ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_%s.lib")
    nl = Netlist(a.netlist)
    print(f"{len(nl.ces)} C-elements, {len(nl.latches)} latches, {len(nl.rtz)} delay-line taps; "
          f"derate {a.early}/{a.late}, {'SPEF' if a.spef else 'NO WIRE LOAD'}")
    coverage(nl)
    work = list(jobs(nl))
    table = defaultdict(dict)
    with tempfile.TemporaryDirectory() as a.tmp:
        libs = {}
        for c, f in CORNERS.items():
            libs[c] = os.path.join(a.tmp, c + ".lib"); cut_liberty(lib % f, libs[c])
        with concurrent.futures.ThreadPoolExecutor(os.cpu_count()) as ex:
            fut = {(k, c): ex.submit(run, nl, a, c, libs[c], w[2], w[3], w[4], f"{c}{k}")
                   for k, w in enumerate(work) for c in CORNERS}
            for (k, c), f in fut.items():
                rows = list(work[k][5](f.result()))
                if rows: table[k][c] = min(rows, key=lambda r: r[1])
                else: fail(f"{work[k][0]} {work[k][1]}: compared nothing at {c}")
    print(f"\n{'slack, ps':28}" + "".join(f"{c:>8}" for c in CORNERS))
    for k, w in enumerate(work):
        row = table[k]
        print(f"{w[0]:7} {w[1]:20}" + "".join(f"{row[c][1]*1000:8.0f}" if c in row else "       -" for c in CORNERS), end="")
        need = a.guard if w[0] in ("bundle", "cond", "out") else 0
        bad = [c for c in row if row[c][1] < need]
        print("   VIOLATED" if bad else "")
        if bad or a.verbose:
            for c in CORNERS:
                if c in row: print(f"          {c}: must be later {row[c][2]:.3f}, must be earlier {row[c][3]:.3f}  at {row[c][0]}")
        for c in bad: fail(f"{w[0]} {w[1]}: slack {row[c][1]*1000:.0f} ps at {c}")
    print()
    for e in sorted(set(errors)): print("ERROR:", e)
    print("TIMING " + ("FAILED" if errors else "MET"))
    sys.exit(bool(errors))

if __name__ == "__main__": main()
