#!/usr/bin/env python3
"""Relative-timing signoff for the MOUSETRAP, Click and synchronous variants.

    sta/loops.py NETLIST [--spef CORNER=FILE ...] [-v]

Same principle as check.py: two paths leave one event, and one must win, within
a corner, with the winner derated early/late.  These loops run through their
own latches and flops, so instead of cutting them up for OpenSTA, this takes
OpenSTA's delay for every cell and wire (as SDF) and walks the paths itself.

  bundle  data is stable at every latch before the request reaches the done latch
  setup   data is stable a setup time before the clock/closing edge
  hold    a latch or flop has captured before its sender can change the data
  gate    a clock-gating input is stable while the clock it gates is high
  block   the "result not yet acknowledged" stall is up before the next request
  width   enables and clocks are high/low for long enough
  start   everything is out of reset before the first event
  out     result pins are stable before req

An arc that is missing, zero or untraceable is an error, as is a latch or flop
that no data check and no hold check covers.
"""
import argparse, concurrent.futures, os, re, subprocess, sys, tempfile
from collections import defaultdict
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import check
from check import CORNERS, EARLY, LATE, LIB, Netlist
OUTS = ("X", "Y", "Q", "Q_N", "GCLK", "L_HI", "L_LO")
SEQ = ("dlh", "dfr", "sdf", "lgcp")
INF = float("inf")
errors = []

def senses(lib):
    """{(cell, in, out): set of (input edge, output edge)} from liberty"""
    s, r = open(lib).read(), {}
    for m in re.finditer(r"\n\s*cell\s*\(\s*\"?%s(\w+)\"?\s*\)\s*{" % LIB, s):
        body = s[m.start():check.close(s, m.end() - 1)]
        for p in re.finditer(r"\n\s*pin\s*\(\s*\"?(\w+)\"?\s*\)\s*{", body):
            if p.group(1) not in OUTS: continue
            pb = body[p.start():check.close(body, p.end() - 1)]
            for t in re.finditer(r"timing\s*\(\s*\)\s*{", pb):
                tb = pb[t.start():check.close(pb, t.end() - 1)]
                rel = re.search(r'related_pin\s*:\s*"(\w+)"', tb); sen = re.search(r"timing_sense\s*:\s*\"?(\w+)", tb)
                sen = sen.group(1) if sen else "non_unate"
                r.setdefault((m.group(1), rel.group(1), p.group(1)), set()).update(
                    {"positive_unate": ("rr", "ff"), "negative_unate": ("rf", "fr")}.get(sen, ("rr", "rf", "fr", "ff")))
    return r

class Graph:
    """Delays of one corner.  Nodes are (instance, pin), or (None, port)."""
    def __init__(self, nl, sdf, sense, early, late):
        self.nl, self.early, self.late = nl, early, late
        self.arcs, self.chk, self.wire = defaultdict(list), defaultdict(dict), {}
        num = r"\((-?[\d.]+)::(-?[\d.]+)\)"
        inst = None
        for l in open(sdf):
            if m := re.match(r"\s*\(INSTANCE (\S*)\)$", l): inst = m.group(1).replace("\\", "")
            elif m := re.search(r"\(INTERCONNECT (\S+) (\S+) %s %s" % (num, num), l):
                n = lambda s: (lambda i, _, p: (i or None, p))(*s.replace("\\", "").rpartition("/"))
                v = [float(x) for x in m.groups()[2:]]
                self.wire[n(m.group(1)), n(m.group(2))] = {"r": v[:2], "f": v[2:]}
            elif m := re.search(r"\(IOPATH (?:\((?:pos|neg)edge )?(\w+)\)? (\w+) %s(?: %s)?" % (num, num), l):
                a, y = m.group(1), m.group(2)
                v = [float(x) if x else None for x in m.groups()[2:]]
                if v[2] is None: v[2:] = v[:2]
                ref = nl.ref[inst]
                sen = sense.get((ref, a, y)) or {"rr", "rf", "fr", "ff"}
                if ref.startswith(("dlh", "dfr")) and a in ("GATE", "CLK"): sen = {"rr", "rf"}
                if ref.startswith(("dlh", "dfr")) and a == "RESET_B": continue
                self.arcs[inst, a].append((y, sen, {"r": v[:2], "f": v[2:]}))
            elif m := re.search(r"\((SETUP|HOLD|RECOVERY) \((\w+)edge (\w+)\) \(\w+ \w+\) %s" % num, l):
                k = (m.group(1), m.group(3), m.group(2)[0].replace("p", "r").replace("n", "f"))
                self.chk[inst][k] = max(self.chk[inst].get(k, -INF), float(m.group(5)))
            elif m := re.search(r"\(WIDTH \((\w+)edge (\w+)\) %s" % num, l):
                self.chk[inst]["WIDTH", m.group(2), m.group(1)[0].replace("p", "r").replace("n", "f")] = float(m.group(4))
        self.sinks = defaultdict(list)
        for i, c in nl.con.items():
            for p, n in c.items():
                if p not in OUTS: self.sinks[n].append((i, p))
        for p in [f"uo_out[{k}]" for k in range(8)] + [f"uio_out[{k}]" for k in range(8)]:
            self.sinks[nl.net(p)].append((None, p))
    def need(self, i, kind, pin, e):
        if (kind, pin, e) not in self.chk[i]: raise SystemExit(f"ERROR: no {kind} limit for {i}/{pin}")
        return self.chk[i][kind, pin, e]

    def walk(self, starts, late, thru=(), stop=(), block=()):
        """Latest (or earliest) arrival {node: {edge: t}}.  Paths pass latches and
        flops only if listed in thru, end at `stop` nodes, avoid `block` nodes."""
        thru, stop, block = set(thru), set(stop), set(block)
        k, pick = (self.late, max) if late else (self.early, min)
        col = 1 if late else 0
        def succ(n):
            i, p = n
            if n in stop or i is None: return
            if p in OUTS:
                for s in self.sinks[self.nl.con[i].get(p)]:
                    if s not in block:
                        w = self.wire.get((n, s), {"r": (0, 0), "f": (0, 0)})
                        yield s, {(e, e): w[e][col] * k for e in "rf"}
            else:
                if self.nl.ref[i].startswith(SEQ) and i not in thru and not self.nl.ref[i].startswith("lgcp"): return
                if self.nl.ref[i].startswith("lgcp") and p != "CLK": return
                acc = {}
                for y, sen, d in self.arcs[n]:
                    for x in sen:
                        v = d[x[1]][col] * k
                        key = (y, x[0], x[1])
                        acc[key] = pick(acc.get(key, v), v)
                for y in {q[0] for q in acc}:
                    if (i, y) not in block: yield (i, y), {(a, b): v for (q, a, b), v in acc.items() if q == y}
        order, state = [], {}
        for s in starts:
            stack = [(s, None)]
            while stack:
                n, it = stack.pop()
                if it is None:
                    if state.get(n) == 2: continue
                    if state.get(n) == 1: raise SystemExit(f"ERROR: loop through {n}")
                    state[n] = 1; it = iter([m for m, _ in succ(n)])
                for m in it:
                    if state.get(m) == 1: raise SystemExit(f"ERROR: loop through {n} -> {m}")
                    if m not in state: stack += [(n, it), (m, None)]; break
                else: state[n] = 2; order.append(n)
        at = defaultdict(dict)
        for s, v in starts.items(): at[s].update(v)
        for n in reversed(order):
            for m, d in succ(n):
                for (a, b), v in d.items():
                    if a in at[n]: at[m][b] = pick(at[m].get(b, at[n][a] + v), at[n][a] + v)
        return {n: v for n, v in at.items() if v}

R, F, RF = {"r": 0.0}, {"f": 0.0}, {"r": 0.0, "f": 0.0}
def get(at, n, edges="rf", pick=min):
    v = [at[n][e] for e in edges if n in at and e in at[n]]
    if not v: raise SystemExit(f"ERROR: nothing arrives at {n} ({edges})")
    return pick(v)

class Variant:
    def __init__(self, g, args):
        self.g, self.nl, self.a, self.rows = g, g.nl, args, []
        self.data, self.held = set(), set()
    def bank(self, pre):
        r = [i for i in self.nl.ref if i.startswith(pre + ".l[")]
        if not r: raise SystemExit(f"ERROR: no bank {pre}")
        return r
    def row(self, kind, name, slacks):
        slacks = list(slacks)
        if not slacks: raise SystemExit(f"ERROR: {kind} {name} compared nothing")
        s, where = min(slacks)
        self.rows.append((kind, name, s, where))
    def pins(self, root_late, root_early):
        z = [(None, f"uo_out[{i}]") for i in range(1, 8)] + [(None, "uio_out[0]")]
        rq = get(root_early, (None, "uo_out[0]"))
        self.root_late, self.root_early = root_late, root_early
        self.row("out", "pins", [(rq - get(root_late, p, pick=max) - self.a.out_margin, p[1]) for p in z])
    def tied(self, i, d, at):
        """A constant input has no arrival; anything else must"""
        if (i, d) in at: return False
        if self.nl.sources(i, d): raise SystemExit(f"ERROR: no path to {i}/{d}")
        return True
    def setup(self, i, at, clk):
        """Slack of data arrivals `at` against a capture edge at `clk`"""
        self.data.add(i)
        d = "GATE" if self.nl.ref[i].startswith("lgcp") else "D"
        if self.tied(i, d, at): return INF
        return min(clk - at[i, d][e] - self.g.need(i, "SETUP", d, e) for e in at[i, d])
    def hold(self, i, at, clk):
        self.held.add(i)
        d = "GATE" if self.nl.ref[i].startswith("lgcp") else "D"
        if self.tied(i, d, at): return INF
        return min(at[i, d][e] - clk - self.g.need(i, "HOLD", d, e) for e in at[i, d])

def mousetrap(g, args):
    v, w = Variant(g, args), g.walk
    n = lambda s: "mt." + s
    A, B, O = v.bank("mt.a.r"), v.bank("mt.b.r"), v.bank("mt.o.r")
    da, nb, ea, eb, eo, rq = n("k_da"), n("k_nb"), (n("k_ea"), "X"), (n("k_eb"), "X"), (n("k_eo"), "X"), n("k_req")
    okpin, fullpin = (n("k_ea"), "B"), (n("k_ea"), "A")
    ctl = [okpin, fullpin, (n("k_eb"), "A"), (n("k_eb"), "B")]
    ebfall, ebrise = ctl[2:]  # k_eb rises with its delayed input and falls with the other
    # A token either finds its stage open (D and req race through the latches) or
    # waits for it to open (they race from the enable).  Both, for each stage.
    for name, src, sd, en, dst, dd in (("A -> B", A, da, ea, B, nb), ("B -> A, out", B, nb, eb, A + O, da)):
        for how, sl, se, in (("flow", {(i, "D"): RF for i in src}, {(sd, "D"): RF}), ("open", {en: R}, {en: R})):
            late = w(sl, True, src, stop=[(i, p) for i in dst + [dd] for p in ("D", "GATE")] + ctl)
            early = w(se, False, [sd], stop=[(dd, "D"), *ctl])
            t = get(early, (dd, "D"))
            v.row("bundle", f"{name}, {how}", [(INF if v.tied(i, "D", late) else t - get(late, (i, "D"), pick=max), i) for i in dst])
            v.data |= set(dst)
        # ... and D, stable when the request arrives, is captured
        early = w({(dd, "D"): RF}, False, [dd], block=[okpin, (n("k_eo"), "B"), ebrise], stop=[(da, "GATE"), (nb, "GATE")])
        v.row("setup", f"{name}, close", [(get(early, (i, "GATE"), "f") - max(g.need(i, "SETUP", "D", e) for e in "rf"), i) for i in dst])
    # Result latches open with A, only if bt.  bt is a B latch
    for how, sl, se in (("flow", {(i, "D"): RF for i in B}, {(nb, "D"): RF}), ("open", {eb: R}, {eb: R})):
        late = w(sl, True, B, stop=[(i, "D") for i in A + O] + ctl)
        early = w(se, False, [nb], stop=[(da, "D"), okpin, *ctl[2:]])
        v.row("gate", f"bt before A opens, {how}", [(get(early, (n("k_eo"), "A"), "r") - get(late, (n("k_eo"), "B"), pick=max), "k_eo")])
        e2 = w({(da, "D"): RF}, False, [da], block=[okpin], stop=[(da, "GATE"), (nb, "GATE"), (nb, "D")])  # da closes A, which clocks req
        t = get(w(se, False, [nb], stop=[(da, "D"), *ctl]), (da, "D")) + get(e2, (rq, "CLK"), "r")
        late = w(sl, True, B, stop=[(i, "D") for i in A + O] + ctl)
        v.row("setup", f"req toggle, {how}", [(v.setup(rq, late, t), rq)])
    # hold: one done bit shuts the receiver and opens the sender
    for name, dst, dd, src, eoB in (("B shuts, A opens", B, nb, A, ()), ("A shuts, B opens", A + O, da, B, [(n("k_eo"), "B")])):
        late = w({(dd, "Q"): RF}, True, block=[okpin, ebrise, *eoB], stop=[(nb, "D"), (da, "D")])
        early = w({(dd, "Q"): RF}, False, src, block=[okpin, ebfall], stop=[(nb, "D"), (da, "D")] + [(i, "D") for i in dst])
        v.row("hold", name, [(v.hold(i, early, get(late, (i, "GATE"), "f", max)), i) for i in dst])
    late = w({(da, "Q"): RF}, True, block=[okpin, (n("k_eo"), "B")], stop=[(nb, "D")])
    early = w({(da, "Q"): RF}, False, B, block=[okpin, ebfall], stop=[(nb, "D")] + [(i, "D") for i in A + O])
    v.row("gate", "A shuts before bt moves", [(get(early, (n("k_eo"), "B")) - get(late, (n("k_eo"), "A"), "f", max), "k_eo")])
    v.row("hold", "req toggle", [(v.hold(rq, early, get(late, (rq, "CLK"), "r", max)), rq)])
    # stall
    late = w({(da, "Q"): RF}, True, [rq], block=[(n("k_free"), "A1")], stop=[okpin, (nb, "D")])
    early = w({(da, "Q"): RF}, False, [nb], block=[(n("k_xa"), "A"), (n("k_xb"), "A")], stop=[fullpin, (nb, "GATE")])
    v.row("block", "stall before next token", [(get(early, fullpin, "r") - get(late, okpin, "f", max), "k_ea")])
    # shortest enables: the token was already waiting
    for name, en, dd, x, dst in (("A open", ea, da, (n("k_ea"), "A"), A + O), ("B open", eb, nb, (n("k_eb"), "A"), B)):
        others = [okpin, ebrise, (n("k_eo"), "B"), (n("k_xb" if en is ea else "k_xa"), "A"), (n("k_xb" if en is ea else "k_xa"), "B")]
        up = w({en: R}, True, stop=[(dd, "D")], block=others)
        half = w({en: R}, False, [dd], stop=[x, *ctl[2:], (nb, "D"), (da, "D")], block=others)
        down = w({x: {"f": get(half, x, "f")}}, False, block=others)
        v.row("width", name, [(get(down, (i, "GATE"), "f") - get(up, (i, "GATE"), "r", max) - g.need(i, "WIDTH", "GATE", "r"), i) for i in dst])
    # reset: nb going up starts it; A closes a loop delay later
    root = ("sel_en[1].a", "X")
    late, early = w({root: R}, True), w({root: R}, False)
    early0 = early
    first = get(w({(nb, "Q"): R}, False, stop=[(da, "D"), fullpin]), (da, "D")) + get(early, (nb, "RESET_B"), "r")
    v.row("start", "reset off before A shuts", [(first - get(late, (i, "RESET_B"), "r", max), i) for i in A + O + [rq, da]])
    # B is open during reset and shuts as it ends: it has to hold A's data by then
    if any("RESET_B" in v.nl.con[i] for i in B): raise SystemExit("ERROR: MOUSETRAP stage B must not be reset")
    # result pins, from the opening of the result latches or data through them
    stop = [(nb, "D"), okpin, (da, "GATE"), (nb, "GATE"), (n("k_nreq"), "A"), (n("k_free"), "A1")]
    zl = max((w({(i, "D"): RF for i in O}, True, O), w({ea: R}, True, O, stop=[(da, "GATE")])),
             key=lambda at: max(get(at, (None, f"uo_out[{k}]"), pick=max) for k in range(1, 8)))
    v.pins(zl, w({(da, "D"): RF}, False, [da, rq], stop=stop))
    v.req_late = w({(da, "D"): RF}, True, [da, rq], stop=stop)
    # Results move again once B has taken the token and A reopens
    v.after = lambda errd: (get(w({(da, "D"): RF}, False, [da], stop=[*ctl, (nb, "D")]), (nb, "D")) +
        get(w({(nb, "D"): RF}, False, [nb, *O], stop=[(i, "D") for i in [da, *A]] + [okpin, *ctl[2:]], block=[(n("k_eo"), "B")]), errd))
    # Shortest time between results is one trip
    v.trip = first - get(early0, (nb, "RESET_B"), "r") + get(w({(da, "D"): RF}, False, [da], stop=[*ctl, (nb, "D")]), (nb, "D"))
    v.data |= {da, nb}; v.held |= {da, nb}  # done bits race nothing but their own request
    return v

def click(g, args):
    v, w = Variant(g, args), g.walk
    n = lambda s: "ck." + s
    R0, p = v.bank("ck.l.r"), n("k_p")
    FF, fire = R0 + [p], (n("k_fire"), "X")
    fa, fb, fc = [(n("k_fire"), x) for x in "ABC"]
    st = [fa, fb, fc]
    again = lambda late, block, edges, s=None: w({fa: {edges: get(w({fire: R}, late, FF, stop=st, block=block), fa, edges, max if late else min)}}, late, stop=[(i, x) for i in FF for x in ("D",)])
    nxt = again(False, [(n("k_full"), "B")], "r")
    CK = {i: get(nxt, (i, "CLK"), "r") for i in FF}
    late = w({fire: R}, True, FF, stop=st); early = w({fire: R}, False, FF, stop=st)
    v.row("setup", "loop", [(v.setup(i, late, CK[i]), i) for i in FF])
    v.row("hold", "loop", [(v.hold(i, early, get(late, (i, "CLK"), "r", max)), i) for i in FF])
    lf = w({fire: R}, True, FF, stop=st, block=[(n("k_free"), "A1"), (n("k_full"), "A")])
    v.row("block", "stall before next click", [(get(w({fire: R}, False, FF, stop=st, block=[(n("k_full"), "B")]), fa, "r") - get(lf, fb, "f", max), "k_fire")])
    ef = w({fire: R}, False, FF, stop=st, block=[(n("k_free"), "A1"), (n("k_full"), "A")])
    first = {q: {"f": get(ef, q, "f")} for q in (fa, fb)}  # an AND falls with its first input
    down = w(first, False, stop=[(i, "CLK") for i in FF])
    ldown = w({fa: {"f": get(lf, fa, "f", max)}}, True, stop=[(i, "CLK") for i in FF])
    v.row("width", "click high", [(get(down, (i, "CLK"), "f") - get(late, (i, "CLK"), "r", max) - g.need(i, "WIDTH", "CLK", "r"), i) for i in FF])
    v.row("width", "click low", [(CK[i] - get(ldown, (i, "CLK"), "f", max) - g.need(i, "WIDTH", "CLK", "f"), i) for i in FF])
    root = ("sel_en[2].a", "X")
    l, e = w({root: R}, True), w({root: R}, False)
    v.row("start", "reset off before first click", [(get(e, (i, "CLK"), "r") - get(l, (i, "RESET_B"), "r", max) - g.need(i, "RECOVERY", "RESET_B", "r"), i) for i in FF])
    v.pins(late, early)
    v.trip = get(w({fire: R}, False, FF, stop=st, block=[(n("k_full"), "B")]), fa, "r")
    return v

def sync(g, args):
    v, w = Variant(g, args), g.walk
    n = lambda s: "sy." + s
    FF, gck, ckr = v.bank("sy.l.r"), (n("k_cg"), "GCLK"), (n("k_ckr"), "A")
    A12, ro, cg = [n("k_a1"), n("k_a2")], n("k_ro"), n("k_cg")
    def ring(tune, late=False):
        blk = [(n(f"k_m{b}"), "A0" if tune & b else "A1") for b in (1, 2, 4, 8)] + [(n("k_cks"), "A1")]
        t = 0
        for e in "rf":
            at = w({(ro, "Y"): {e: 0.0}}, late, stop=[(ro, "B")], block=blk)
            t += get(at, (ro, "B"), e) + max(x for y, _, d in g.arcs[ro, "B"] for x in [d["f" if e == "r" else "r"][0]]) * (g.late if late else g.early)
        return t
    late, early = w({gck: R}, True, FF), w({gck: R}, False, FF)
    # The period this needs, beyond which the setup slack at each ring step follows
    need = [(-v.setup(i, late, get(early, (i, "CLK"), "r")), i) for i in FF]
    l2, e2 = w({ckr: R}, True, FF + A12), w({ckr: R}, False, FF + A12)
    need += [(-v.setup(i, l2, get(e2, (i, "CLK"), "r")), i) for i in A12[1:]] + [(-v.setup(cg, l2, get(e2, (cg, "CLK"), "r")), cg)]
    v.data |= set(A12); v.held |= set(A12)
    worst, where = max(need)
    v.periods = {t: ring(t) for t in range(1, 16)}
    v.need = worst
    v.row("setup", "loop, tune 15", [(v.periods[15] - worst, where)])
    v.row("hold", "loop", [(v.hold(i, early, get(late, (i, "CLK"), "r", max)), i) for i in FF])
    v.row("hold", "clock gate, ack sync", [(v.hold(i, e2, get(l2, (i, "CLK"), "r", max)), i) for i in (cg, n("k_a2"))])
    # Half a period high at least; the ring's halves are nearly equal, so take 0.4
    hi = w({gck: RF}, False), w({gck: RF}, True)
    v.row("width", "clock high/low", [(0.4 * v.periods[1] + get(hi[0], (i, "CLK"), a) - get(hi[1], (i, "CLK"), b, max) - g.need(i, "WIDTH", "CLK", b), i) for i in FF for a, b in ("fr", "rf")])
    root = ("sel_en[3].a", "X")
    l = w({root: R}, True, stop=[(ro, "A")])
    first = get(w({root: R}, False, stop=[(ro, "A")]), (ro, "A"), "r")
    first += get(w({(ro, "A"): RF}, False, stop=[ckr, (ro, "B")] , block=[(n("k_l.s[0].dly"), "A")]), ckr)  # ring stops high, so its first edge falls
    v.row("start", "reset off before first clock", [(first - get(l, (i, "RESET_B"), "r", max) - g.need(i, "RECOVERY", "RESET_B", "r"), i) for i in FF + A12])
    v.pins(late, early)
    v.trip = v.need  # any faster and the results are wrong anyway
    return v

def fourphase(g, args):
    """Only what the result checker sees of it; check.py does the rest"""
    v, w, nl = Variant(g, args), g.walk, g.nl
    T, i3 = check.T, (nl.ce("i3") + ".i2", "Y")
    lat = nl.stage("i3")
    other = [(i, p) for i, c in nl.con.items() if i.startswith(T) and not i.startswith((T + "i3.", T + "i5.", T + "i9.", T + "dout.", T + "i4")) for p in c if p not in OUTS]
    other += [(c + ".i1", "B1") for c in nl.ces] + [(c + ".i1", "B2") for c in nl.ces]
    nack, ce = (T + "i3.nack", "A"), nl.ce("i3")
    into = [(ce + s, p) for s, p in ((".i0", "A"), (".i0", "B"), (".i1", "A1"), (".i1", "A2"))]
    late = w({i3: R}, True, lat, block=other + [nack], stop=into)
    slow = [(i, "B") for i in nl.rtz] + [(T + "i5.yreq", "A"), (T + "i5.zreq", "A")]
    early = w({i3: R}, False, block=other + slow + [nack], stop=into)
    v.root_late, v.root_early = late, early
    # Up: req, ack, i9, demux ack, i3 falls.  Down: req, ack, ... i3 rises, data moves
    req, tap = ("freerun", "A1"), ("chk.k_n", "A")
    rq = (nl.driver[nl.con["freerun"]["A1"]], "X")
    def leg(start, edge, end, e, blk): return get(w({start: {edge: 0.0}}, False, block=other + blk, stop=into + [end]), end, e)
    def through(edge):  # i3 output after req moved this way
        blk = other + slow
        at = w({rq: {edge: 0.0}}, False, block=blk, stop=[i3])
        return get(at, i3, "f" if edge == "r" else "r")
    fast = [(T + "i5.yreq", "A"), (T + "i5.zreq", "A")]  # the delay lines empty by their short cuts
    up = get(w({i3: R}, False, block=other + slow + [nack], stop=into + [tap]), rq, "r") + through("r")
    v.fall = up + leg(i3, "f", tap, "f", [nack] + fast)
    v.late = get(w({rq: F}, True, stop=[(nl.driver[nl.con["chk.k_m"]["A0"]], "Y"), req]), tap, "f", max), tap
    v.after = lambda errd: through("f") + get(w({i3: R}, False, lat, block=other + [nack], stop=into), errd)
    v.trip = v.fall
    return v

def checker(g, args, four, others):
    """res_check, against each variant that feeds it"""
    v, w = Variant(g, args), g.walk
    n = lambda s: "chk." + s
    FF = v.bank("chk.r"); err = [i for i in FF if g.nl.con[i]["Q"] == g.nl.net("uio_out[3]") or i.endswith("l[14].ff")]
    if len(err) != 1: raise SystemExit("ERROR: which checker flop is err?")
    err, tick = err[0], (n("k_m"), "X")
    # Four-phase: at req's fall.  Two-phase: a pulse at each edge, which rises with
    # the direct input and falls with the delayed one
    ln, clk = (n("k_l.s[0].dly"), "A"), (err, "CLK")
    ck = get(w({four.late[1]: {"f": four.fall}}, False), clk, "r")
    v.row("setup", "checker, four-phase", [(v.setup(err, {(err, "D"): four.root_late[err, "D"]}, ck), err)])
    ck = get(w({four.late[1]: {"f": four.late[0]}}, True), clk, "r", max)
    v.row("hold", "checker, four-phase", [(four.after((err, "D")) - ck - g.need(err, "HOLD", "D", "r"), err)])
    for name, s in others:
        blk = [(n("k_m"), "A0"), (n("k_p"), "B")]
        t = lambda at, late: get(w({ln: at[ln]}, late, block=blk), clk, "r", max if late else min)
        v.row("setup", f"checker, {name}", [(v.setup(err, {(err, "D"): s.root_late[err, "D"]}, t(s.root_early, False)), err)])
        # Only x = 0 (b == 0 at once) takes a single trip, and it follows x = 255:
        # both results are 0.  So data that CHANGES is at least one more trip away
        soon = s.trip + s.after((err, "D")) if hasattr(s, "after") else s.trip + get(s.root_early, (err, "D"))
        v.row("hold", f"checker, {name}", [(soon - t(getattr(s, "req_late", s.root_late), True) - g.need(err, "HOLD", "D", "r"), err)])
    late, early = w({tick: R}, True, FF), w({tick: R}, False, FF)
    trip = min(s.trip for _, s in others + [("", four)])
    v.row("setup", "checker, next result", [(v.setup(i, late, trip + get(early, (i, "CLK"), "r")), i) for i in FF])
    v.row("hold", "checker", [(v.hold(i, early, get(late, (i, "CLK"), "r", max)), i) for i in FF])
    p = n("k_p")
    up = get(w({(p, "A"): RF}, True, block=[(n("k_m"), "A0")]), (err, "CLK"), "r", max)
    dn = get(w({(n("k_w.s[0].dly"), "A"): RF}, False, block=[(n("k_m"), "A0")]), (err, "CLK"), "f")
    v.row("width", "checker pulse", [(dn - up - g.need(err, "WIDTH", "CLK", "r"), err)])
    dl = get(w({(n("k_w.s[0].dly"), "A"): RF}, True, block=[(n("k_m"), "A0")]), (err, "CLK"), "f", max)
    v.row("width", "checker gap", [(trip - dl - g.need(err, "WIDTH", "CLK", "f"), err)])
    return v

VARIANTS = {"MOUSETRAP": (mousetrap, "mt."), "Click": (click, "ck."), "sync": (sync, "sy."), "checker": (None, "chk.")}

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("netlist")
    ap.add_argument("--early", type=float, default=EARLY)
    ap.add_argument("--late", type=float, default=LATE)
    ap.add_argument("--out-margin", type=float, default=0.3)
    ap.add_argument("--guard", type=float, default=0.0, help="slack demanded of bundle/setup/hold/gate before layout")
    ap.add_argument("--spef", action="append", default=[], metavar="CORNER=FILE")
    ap.add_argument("--sta", default=os.environ.get("STA", "sta"))
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    spef = dict(s.split("=", 1) for s in a.spef)
    if spef and set(spef) != set(CORNERS): raise SystemExit("ERROR: give --spef for all of " + " ".join(CORNERS))
    pdk = os.path.join(os.environ["PDK_ROOT"], "ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_%s.lib")
    nl = Netlist(a.netlist)
    sense = senses(pdk % CORNERS["tt"])
    res = {}
    with tempfile.TemporaryDirectory() as t:
        def sdf(c):
            f = os.path.join(t, c + ".sdf")
            r = subprocess.run([a.sta, "-no_splash", "-no_init", "-exit", HERE + "/sdf.tcl"], capture_output=True, text=True,
                               env=dict(os.environ, NETLIST=a.netlist, SDF=f, SPEF=spef.get(c, ""), LIB=pdk % CORNERS[c]))
            if not os.path.exists(f): raise SystemExit("ERROR: no SDF\n" + r.stdout + r.stderr)
            return f
        with concurrent.futures.ThreadPoolExecutor(3) as ex: files = dict(zip(CORNERS, ex.map(sdf, CORNERS)))
        for c in CORNERS:
            g = Graph(nl, files[c], sense, a.early, a.late)
            for name, (fn, pre) in VARIANTS.items():
                if fn: res[name, c] = fn(g, a)
            res["checker", c] = checker(g, a, fourphase(g, a), [(m, res[m, c]) for m, (fn, _) in VARIANTS.items() if fn])
    print(f"derate {a.early}/{a.late}, {'SPEF' if spef else 'NO WIRE LOAD'}")
    print(f"\n{'slack, ps':46}" + "".join(f"{c:>8}" for c in CORNERS))
    bad = 0
    for name, (fn, pre) in VARIANTS.items():
        vs = [res[name, c] for c in CORNERS]
        seq = {i for i, r in nl.ref.items() if i.startswith(pre) and r.startswith(SEQ)}
        for what, got in (("data", vs[0].data), ("hold", vs[0].held)):
            if seq - got: bad += 1; print(f"ERROR: {name}: no {what} check covers {sorted(seq - got)[:5]}")
        for rows in zip(*[v.rows for v in vs]):
            kind, what = rows[0][:2]
            need = a.guard if kind in ("bundle", "setup", "hold", "gate", "out") else 0
            viol = any(r[2] < need for r in rows); bad += viol
            print(f"{name:10}{kind:7} {what:28}" + "".join(f"{r[2]*1000:8.0f}" for r in rows) + ("   VIOLATED" if viol else "") + (f"   {rows[1][3]}" if a.verbose or viol else ""))
    print("\nsynchronous clock, ns" + " " * 25 + "".join(f"{c:>8}" for c in CORNERS))
    print(f"{'needed, with derate':46}" + "".join(f"{res['sync', c].need:8.3f}" for c in CORNERS))
    for t in range(1, 16): print(f"{f'ring, tune {t}':46}" + "".join(f"{res['sync', c].periods[t]:8.3f}{'' if res['sync', c].periods[t] >= res['sync', c].need else '*'}" for c in CORNERS))
    print("(* too fast to be safe)")
    print("\nTIMING " + (f"FAILED ({bad})" if bad else "MET"))
    sys.exit(bool(bad))
if __name__ == "__main__": main()
