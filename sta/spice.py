#!/usr/bin/env python3
"""Race one stage's data against its request in ngspice, on the routed netlist.

    sta/spice.py NETLIST SPEF [SENDER:RECEIVER | click | mousetrap ...]

check.py trusts liberty.  If transistors make datapath cells and delay cells
deviate from liberty by different amounts, the difference comes out of the
margin, and the --early/--late derate has to cover it.  This measures it.

For each pair the cells between the two latch banks are cut out, with every
net loaded by its extracted wire capacitance plus the pin capacitance of
receivers left out.  Random operands are tried in gate-level simulation (SDF,
all from liberty); the slowest few then run in ngspice at each corner.

  request  launching C-element's output -> first receiving latch GATE rising
  data     same event -> last receiving latch D settling

Reported per run: both arrivals from SPICE, their ratio to the liberty
prediction FOR THE SAME OPERANDS, and the margin in SPICE.  `skew` is how
much more the data slowed relative to liberty than the request did; positive
eats margin.  With --mc, device mismatch is sampled on top.  Worst skew plus three
sigma must stay below LATE/EARLY-1 in check.py.
"""
import argparse, concurrent.futures, os, random, re, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from check import CORNERS, EARLY, LATE, LIB, Netlist
OUTS = ("X", "Y", "Q", "Q_N", "L_HI", "L_LO")
SPICE = {"ff": ("mos_ff", 1.32, -40), "tt": ("mos_tt", 1.20, 25), "ss": ("mos_ss", 1.08, 125)}
# ns: sender closes, new operands, receiver armed, launch
CLOSE, NEW, ARM, GO = 0.5, 2.0, 3.5, 4.0
TAIL = {"ff": 2.4, "tt": 3.5, "ss": 5.5}

def wire_caps(path):
    s = open(path).read()
    unit = re.search(r"\*C_UNIT\s+([\d.]+)\s+(\w+)", s)
    if unit.groups() != ("1", "PF") and unit.group(2) != "PF": sys.exit("ERROR: SPEF not in pF")
    names = dict(re.findall(r"^\*(\d+) (\S+)$", s[s.index("*NAME_MAP"):s.index("*D_NET")], re.M))
    return {names[i].replace("\\", ""): float(c) for i, c in re.findall(r"^\*D_NET \*(\d+) (\S+)", s, re.M)}

def pin_caps(lib):
    caps, cell, pin = {}, None, None
    for l in open(lib):
        m = re.match(r'\s*cell\s*\(\s*"?%s(\w+)' % LIB, l)
        if m: cell = m.group(1)
        m = re.match(r'\s*pin\s*\(\s*"?(\w+)', l)
        if m: pin = m.group(1)
        m = re.match(r"\s*capacitance\s*:\s*([\d.eE+-]+)", l)
        if m: caps.setdefault((cell, pin), float(m.group(1)))
    return caps

class Cut:
    """The cells between stage S and stage R, both C-elements included."""
    def __init__(self, nl, S, R):
        self.nl, cs, cr = nl, nl.ce(S), nl.ce(R)
        self.con, self.loop = nl.con, False
        self.src, self.dst = nl.stage(S), nl.stage(R)
        stop = {nl.con[c + ".i1"][p] for c in (cs,) for p in ("A1", "A2")}
        self.req, self.sb = nl.con[cs + ".i1"]["A1"], nl.con[cs + ".i1"]["A2"]
        self.rb = nl.con[cr + ".i1"]["A2"]
        self.q = nl.con[cs + ".i2"]["Y"]
        self.d = {nl.con[l]["D"] for l in self.src}
        self.reset = {c[p] for i, c in nl.con.items() for p in ("B", "A_N")
                      if i in (cs + ".i2", cr + ".i2") and p in c and c[p] != nl.con[i[:-1] + "1"]["Y"]}
        rst = {nl.con[l]["RESET_B"] for l in self.src + self.dst if "RESET_B" in nl.con[l]}
        self.high = rst
        edge = stop | {self.rb} | self.d | self.reset | rst
        self.cells, todo = set(), list(self.dst)
        while todo:
            i = todo.pop()
            if i in self.cells: continue
            self.cells.add(i)
            for p, n in nl.con[i].items():
                if p in OUTS or n in edge: continue
                if n not in nl.driver: sys.exit(f"ERROR: {n} has no driver")
                todo.append(nl.driver[n])
        if not set(self.src) & self.cells: sys.exit(f"ERROR: {S} does not feed {R}")
        foreign = [i for i in self.cells if i in nl.latches and i not in self.src + self.dst]
        if foreign: sys.exit(f"ERROR: {S}->{R} also depends on {foreign[:2]}")
        self.cells = sorted(self.cells)
        nets = {n for i in self.cells for n in nl.con[i].values()}
        self.id = {n: f"n{k}" for k, n in enumerate(sorted(nets))}
        self.inst = {i: f"u{k}" for k, i in enumerate(self.cells)}
        self.ops = sorted(self.d & nets)                       # operand bits, in a fixed order
        self.D = sorted({nl.con[l]["D"] for l in self.dst})
        self.G = sorted({nl.con[l]["GATE"] for l in self.dst})
        self.inputs = [self.req, self.sb, self.rb, *sorted(self.reset | rst), *self.ops]

class LoopCut:
    """A loop of loops.v, opened at the inputs of its latches or flops.

    The enable is driven directly: once to load the old operands, then again to
    launch the new ones.  Request is the matched delay's far end."""
    LOOPS = {  # enable, source bank and its done bit, receivers, request
        "click": (("ck.k_fire", "X"), "ck.l.r.l[", "ck.k_p", "ck.l.r.l[", ("ck.k_full", "X")),
        "mousetrap": (("mt.k_eb", "X"), "mt.b.r.l[", "mt.k_nb", "mt.a.r.l[", ("mt.k_lb", None))}
    def __init__(self, nl, name):
        en, src, done, dst, req = self.LOOPS[name]
        self.nl, self.loop = nl, True
        self.q = nl.con[en[0]][en[1]]
        src = [i for i in nl.ref if i.startswith(src)]; dst = [i for i in nl.ref if i.startswith(dst)]
        if not src or not dst: sys.exit(f"ERROR: no {name} loop in this netlist")
        G = nl.con["mt.k_da"]["D"] if name == "mousetrap" else nl.con[req[0]][req[1]]
        self.D = sorted({nl.con[i]["D"] for i in dst if nl.sources(i, "D")}); self.G = [G]
        # Cut the loop: a source's D is an operand, not the net it is wired to
        self.con = {i: dict(c) for i, c in nl.con.items()}
        for i in src + [done]: self.con[i]["D"] = "op:" + i
        rst = {c["RESET_B"] for i, c in nl.con.items() if i in src + [done] and "RESET_B" in c}
        self.cells, todo = set(), [nl.driver[n] for n in [*self.D, G]]
        while todo:
            i = todo.pop()
            if i in self.cells: continue
            self.cells.add(i)
            for p, n in self.con[i].items():
                if p in OUTS or n in rst or n == self.q or n.startswith("op:"): continue
                if n not in nl.driver: sys.exit(f"ERROR: {n} has no driver")
                todo.append(nl.driver[n])
        bad = [i for i in self.cells if nl.ref[i].startswith(("dlh", "dfr")) and i not in src + [done]]
        if bad: sys.exit(f"ERROR: {name} also depends on {bad[:2]}")
        if done not in self.cells: sys.exit(f"ERROR: {name}: request does not come from {done}")
        self.cells = sorted(self.cells)
        nets = {n for i in self.cells for n in self.con[i].values()}
        self.id = {n: f"n{k}" for k, n in enumerate(sorted(nets))}
        self.inst = {i: f"u{k}" for k, i in enumerate(self.cells)}
        self.tog = "op:" + done
        self.ops = sorted(n for n in nets if n.startswith("op:") and n != self.tog)
        self.high = sorted(rst & nets); self.reset = []
        self.inputs = [self.q, self.tog, *self.high, *self.ops]

def gate_sim(cut, sdf, work, vectors, models, udp):
    """Return [(request, data)] in ps for each (old, new) operand pair."""
    I, nl, n = cut.id, cut.nl, len(cut.ops)
    v = ["`timescale 1ps/1ps", "module sub(" + ", ".join(f"input {I[x]}" for x in cut.inputs) + ");"]
    v += [f"wire {I[x]};" for x in I if x not in cut.inputs]
    for i in cut.cells:
        v.append(f"{LIB}{nl.ref[i]} {cut.inst[i]}(" + ", ".join(f".{p}({I[x]})" for p, x in cut.con[i].items()) + ");")
    loop = cut.loop
    v += ["endmodule", "module tb;", "reg req, sb, rb;", f"reg [{n-1}:0] op;", f"reg [{2*n-1}:0] vec[0:{len(vectors)-1}];",
          "realtime go, g, d; integer k;",
          "sub s(" + ", ".join(([".%s(req)" % I[cut.q], ".%s(sb)" % I[cut.tog]] if loop else [".%s(req)" % I[cut.req], ".%s(sb)" % I[cut.sb], ".%s(rb)" % I[cut.rb]])
                               + [f".{I[x]}(1'b0)" for x in cut.reset] + [f".{I[x]}(1'b1)" for x in cut.high]
                               + [f".{I[x]}(op[{k}])" for k, x in enumerate(cut.ops)]) + ");",
          f'initial begin $sdf_annotate("{sdf}", s); $readmemh("{work}/vec", vec);',
          "for (k = 0; k < %d; k = k + 1) begin" % len(vectors),
          f"  req = 0; sb = 0; op = vec[k][{2*n-1}:{n}]; #5000 req = 1; #20000 req = 0; #5000 sb = 1; op = vec[k][{n-1}:0]; #5000 g = 0; d = 0; go = 0; req = 1; #20000" if loop else
          f"  rb = 0; req = 1; sb = 1; op = vec[k][{2*n-1}:{n}]; #20000 req = 0; sb = 0; #20000 op = vec[k][{n-1}:0];",
          "" if loop else "  #2000 rb = 1; #2000 g = 0; d = 0; go = 0; req = 1; sb = 1; #20000",
          '  $display("V %0d %.1f %.1f", k, g - go, d ? d - go : 0.0); end $finish; end',
          f"always @(posedge s.{I[cut.q]}) go = $realtime;"]
    v += [f"always @(posedge s.{I[x]}) if (g == 0 && go > 0) g = $realtime;" for x in cut.G]
    v += [f"always @(s.{I[x]}) if (go > 0) d = $realtime;" for x in cut.D] + ["endmodule"]
    open(work + "/sub.v", "w").write("\n".join(v))
    open(work + "/vec", "w").write("\n".join("%x" % (a << n | b) for a, b in vectors))
    r = subprocess.run(["iverilog", "-g2012", "-gspecify", "-s", "tb", "-o", work + "/sub", work + "/sub.v", models, udp], capture_output=True, text=True)
    if r.returncode: sys.exit(r.stdout + r.stderr)
    o = subprocess.run([work + "/sub"], capture_output=True, text=True).stdout
    if "SDF ERR" in o: sys.exit("ERROR: annotation failed\n" + o[:1500])
    res = [(float(a), float(b)) for a, b in re.findall(r"^V \d+ (\S+) (\S+)$", o, re.M)]
    if len(res) != len(vectors) or min(a for a, _ in res) <= 0: sys.exit("ERROR: request lost in gate simulation\n" + o[:500])
    return res

def cut_sdf(cut, raw, out):
    raw = re.sub(r"\n( *)\(TIMINGCHECK.*?\n\1\)", "", raw, flags=re.S)
    head, *blocks = raw.split("\n (CELL\n")
    keep = [re.sub(r"\n *\((VOLTAGE|PROCESS|TEMPERATURE|DIVIDER)[^\n]*", "", head)]
    seen = set()
    for k, b in enumerate(blocks):
        m = re.search(r"\(INSTANCE ?(\S*)\)", b)
        i = m.group(1).replace("\\", "")
        if i not in cut.inst: continue
        seen.add(i)
        b = b.replace(m.group(0), f"(INSTANCE {cut.inst[i]})")
        b = re.sub(r"\((-?[\d.]+)::(-?[\d.]+)\)", lambda g: "(%s)" % max(0, float(g.group(2))), b)
        if k == len(blocks) - 1: b = b.rstrip()[:-1]
        keep.append(b)
    miss = [i for i in cut.cells if i not in seen and "tie" not in cut.nl.ref[i]]
    if miss: sys.exit(f"ERROR: no delays for {miss[:3]}")
    open(out, "w").write("\n (CELL\n".join(keep) + "\n)\n")

def ngspice(cut, corner, old, new, wires, pins, ports, work, tag, seed=None):
    nl, I = cut.nl, cut.id
    lib, vdd, temp = SPICE[corner]
    if seed is not None: lib += "_mismatch"
    c = [f"* {corner}", f".option temp={temp}" + (f" seed={seed}" if seed is not None else ""), f".lib cornerMOSlv.lib {lib}", f".include {'mmcells' if seed is not None else 'sg13cmos5l_stdcell'}.spice", f"Vdd vdd 0 {vdd}"]
    for i in cut.cells:
        conn = dict(cut.con[i], VDD=None, VSS=None)
        c.append(f"X{cut.inst[i]} " + " ".join({"VDD": "vdd", "VSS": "0"}.get(p) or I[conn[p]] for p in ports[nl.ref[i]]) + f" {LIB}{nl.ref[i]}")
    load = dict.fromkeys(I, 0.0)
    for i, con in nl.con.items():
        if i in cut.inst: continue
        for p, n in con.items():
            if n in load and p not in OUTS: load[n] += pins[(nl.ref[i], p)]
    nowire = 0
    for k, (n, x) in enumerate(I.items()):
        if n not in wires and not n.startswith("op:"): nowire += 1
        c.append(f"C{k} {x} 0 {wires.get(n, 0) + load[n]:.6f}p")
    if nowire > len(I) // 10: sys.exit(f"ERROR: {nowire} of {len(I)} nets have no SPEF entry")
    e = 0.05
    def src(net, first, *steps):
        v, pts = first, [f"0 {first*vdd}"]
        for t, to in steps:
            if to != v: pts += [f"{t}n {v*vdd}", f"{t+e}n {to*vdd}"]
            v = to
        c.append(f"V{I[net]} {I[net]} 0 " + (f"PWL({' '.join(pts)})" if len(pts) > 1 else str(first * vdd)))
    if cut.loop:
        src(cut.q, 0, (0.2, 1), (1.5, 0), (GO, 1)); src(cut.tog, 0, (NEW, 1))
    else:
        src(cut.req, 1, (CLOSE, 0), (GO, 1)); src(cut.sb, 1, (CLOSE, 0), (GO, 1)); src(cut.rb, 0, (ARM, 1))
    for x in cut.reset: src(x, 0)
    for x in cut.high: src(x, 1)
    for k, x in enumerate(cut.ops): src(x, old >> k & 1, (NEW, new >> k & 1))
    probes = {"q": cut.q, **{f"g{k}": x for k, x in enumerate(cut.G)}, **{f"d{k}": x for k, x in enumerate(cut.D)}}
    c += [f".save " + " ".join(f"v({I[x]})" for x in probes.values()), ".control",
          f"tran 5p {GO + TAIL[corner]}n 0 5p"]
    for m, x in probes.items():
        edge = "cross=last" if m[0] == "d" else "rise=last"
        c.append(f"meas tran {m} when v({I[x]})={vdd/2} {edge}")
    c += [f"meas tran end{m} find v({I[x]}) at={GO + TAIL[corner] - 0.02}n" for m, x in probes.items()]
    c += ["echo FINISHED", "quit", ".endc", ".end"]
    f = f"{work}/{tag}.sp"
    open(f, "w").write("\n".join(c) + "\n")
    env = dict(os.environ, PDK="ihp-sg13cmos5l", OMP_NUM_THREADS="1")
    r = subprocess.run(["ngspice", "-b", f], capture_output=True, text=True, env=env, cwd=work)
    o = r.stdout + r.stderr
    if "FINISHED" not in o: sys.exit(f"ERROR: ngspice failed on {tag}\n{o[-1500:]}")
    val = {k: float(x) for k, x in re.findall(r"^(\w+)\s*=\s*([-\d.eE+]+)", o, re.M)}
    q = val["q"]
    if q < GO * 1e-9: sys.exit(f"ERROR: {tag}: launch not seen")
    gates = [val[f"g{k}"] for k in range(len(cut.G))]
    data = [val[f"d{k}"] for k in range(len(cut.D)) if val.get(f"d{k}", 0) > q]
    if min(gates) < q or not data: sys.exit(f"ERROR: {tag}: no race seen")
    settled = {x: round(val[f"endd{k}"] / vdd, 1) for k, x in enumerate(cut.D)}
    if any(x not in (0, 1) for x in settled.values()): sys.exit(f"ERROR: {tag}: data not settled")
    return (min(gates) - q) * 1e12, (max(data) - q) * 1e12

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("netlist"); ap.add_argument("spef")
    ap.add_argument("pairs", nargs="*", default=["i6:i8", "i8:i78", "ii3:ii1", "click", "mousetrap"])
    ap.add_argument("--tries", type=int, default=20000); ap.add_argument("--worst", type=int, default=3)
    ap.add_argument("--mc", type=int, default=0, metavar="N", help="also N device-mismatch samples of the slowest operands")
    ap.add_argument("--corners", nargs="+", choices=CORNERS, default=list(CORNERS))
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) * 3 // 4))
    ap.add_argument("--sta", default=os.environ.get("STA", "sta"))
    a = ap.parse_args()
    pdk = os.path.join(os.environ["PDK_ROOT"], "ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell")
    nl, wires = Netlist(a.netlist), wire_caps(a.spef)
    ports = {m[0]: m[1].split() for m in re.findall(r"^\.subckt %s(\w+) (.*)$" % LIB, open(pdk + "/spice/sg13cmos5l_stdcell.spice").read(), re.M)}
    worst = 0
    with tempfile.TemporaryDirectory() as t:
        m = open(pdk + "/verilog/sg13cmos5l_stdcell.v").read()
        open(t + "/cells.v", "w").write(re.sub(r"\n[^\n]*(wire delayed_|\$(setuphold|recrem|width))[^\n]*", "", m).replace("delayed_", ""))
        # Mismatch is off unless each transistor asks for it; the cells do not
        cells, k = re.subn(r"(?m)^(X.* sg13_lv_[np]mos .*)$", r"\1 mm_ok=1", open(pdk + "/spice/sg13cmos5l_stdcell.spice").read())
        if not k: sys.exit("ERROR: no transistors found to give mismatch")
        open(t + "/mmcells.spice", "w").write(cells)
        # ngspice prefers a .spiceinit in its working directory.  Left to itself
        # it uses many threads per run, and parallel runs then starve each other.
        init = open(pdk + "/../../libs.tech/ngspice/.spiceinit").read()
        open(t + "/.spiceinit", "w").write(init + "\nset num_threads=1\n")
        raw, pins = {}, {}
        for c, f in CORNERS.items():
            lib = f"{pdk}/lib/sg13cmos5l_stdcell_{f}.lib"
            pins[c] = pin_caps(lib)
            subprocess.run([a.sta, "-no_splash", "-no_init", "-exit", HERE + "/sdf.tcl"], check=True, capture_output=True,
                           env=dict(os.environ, NETLIST=os.path.abspath(a.netlist), LIB=lib, SPEF=os.path.abspath(a.spef), SDF=f"{t}/{c}.sdf"))
            raw[c] = open(f"{t}/{c}.sdf").read()
        jobs, rnd = [], random.Random(1)
        for pr in a.pairs:
            S, R = (pr + ":loop").split(":")[:2]; cut = LoopCut(nl, S) if R == "loop" else Cut(nl, S, R); n = len(cut.ops)
            def lib_run(c, vecs):
                w = f"{t}/{S}{R}{c}"; os.makedirs(w, exist_ok=True)
                cut_sdf(cut, raw[c], w + "/sub.sdf")
                return gate_sim(cut, w + "/sub.sdf", w, vecs, t + "/cells.v", pdk + "/verilog/sg13cmos5l_udp.v")
            vecs = [(rnd.getrandbits(n), rnd.getrandbits(n)) for _ in range(a.tries)]
            r = lib_run("tt", vecs)
            top = [vecs[k] for k in sorted(range(len(r)), key=lambda k: -r[k][1])[:a.worst]]
            print(f"{S} -> {R}: {len(cut.cells)} cells, {n} operand bits, slowest data of {a.tries} tries {max(d for _, d in r):.0f} ps (liberty, tt)")
            for c in a.corners:
                for k, (v, lb) in enumerate(zip(top, lib_run(c, top))): jobs.append((cut, pr, c, k, v, lb))
        print(f"\n{'':10}corner #   request  /lib     data  /lib     skew   margin, ps (liberty)", flush=True)
        with concurrent.futures.ThreadPoolExecutor(a.jobs) as ex:
            fut = [ex.submit(ngspice, cut, c, *v, wires, pins[c], ports, t, f"{pr.replace(':','_')}_{c}{k}") for cut, pr, c, k, v, _ in jobs]
            for (cut, pr, c, k, v, (lg, ld)), f in zip(jobs, fut):
                g, d = f.result(); skew = (d / ld) / (g / lg) - 1; worst = max(worst, skew)
                print(f"{pr:10}{c:6} {k} {g:9.0f} {g/lg:5.3f} {d:8.0f} {d/ld:5.3f} {skew*100:+7.1f}% {g-d:8.0f} ({lg-ld:.0f})", flush=True)
            if a.mc:
                print(f"\nmismatch, {a.mc} samples    data/request against the matched run: mean, sigma, worst   margin min, ps")
                first = [(j, f.result()) for j, f in zip(jobs, fut) if j[3] == 0]
                mc = [[ex.submit(ngspice, j[0], j[2], *j[4], wires, pins[j[2]], ports, t, f"mc_{n}_{s}", s) for s in range(1, a.mc + 1)]
                      for n, (j, _) in enumerate(first)]
                for (j, (g0, d0)), fs in zip(first, mc):
                    v = [f.result() for f in fs]
                    q = [(d / g) / (d0 / g0) - 1 for g, d in v]
                    if len(set(v)) < 2: sys.exit("ERROR: mismatch samples are all identical")
                    mean = sum(q) / len(q); sd = (sum((x - mean) ** 2 for x in q) / (len(q) - 1)) ** 0.5
                    print(f"{j[1]:10}{j[2]:6} {mean*100:+6.2f}% {sd*100:5.2f}% {max(q)*100:+6.2f}% {min(g-d for g, d in v):8.0f}", flush=True)
    print(f"\nworst skew {worst*100:+.1f}%; check.py allows {(LATE/EARLY-1)*100:+.1f}%, mismatch included")

if __name__ == "__main__": main()
