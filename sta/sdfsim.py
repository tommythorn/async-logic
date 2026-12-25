#!/usr/bin/env python3
"""Gate-level simulation with SDF delays: an independent check on check.py.

    sta/sdfsim.py NETLIST [--spef CORNER=FILE ...] [--ack PS ...]

Unlike check.py this knows nothing about which paths matter; it runs the chip
and compares the output with x*(x+1).  It covers only delays that actually
occur in the run, so it can refute timing, not prove it.

Each corner runs three ways: delays as computed, and `skewed`, with control
early and data late (what the derates in check.py assume), and the reverse
(which stresses hold).
"""
import argparse, concurrent.futures, os, re, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from check import CORNERS, EARLY, LATE, LIB
CONTROL = re.compile(r"\.d0\.|dout|\.nack|\.cg|oreq|oack|yreq|zreq|\.ny$|(^|\.)k_(?!rb|ld|to|cg)")

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("netlist")
    ap.add_argument("--spef", action="append", default=[], metavar="CORNER=FILE")
    ap.add_argument("--ack", type=int, nargs="+", default=[0, 5000, 100000])
    ap.add_argument("--tune", type=int, default=15, help="ring setting of the synchronous variant")
    ap.add_argument("--no-free", action="store_true", help="skip the run with ack tied to req on chip")
    ap.add_argument("--early", type=float, default=EARLY)
    ap.add_argument("--late", type=float, default=LATE)
    ap.add_argument("-n", type=int, default=300)
    ap.add_argument("--sta", default=os.environ.get("STA", "sta"))
    a = ap.parse_args()
    spef = dict(s.split("=", 1) for s in a.spef)
    pdk = os.path.join(os.environ["PDK_ROOT"], "ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell")
    bad, jobs = 0, []
    with tempfile.TemporaryDirectory() as t:
        P = lambda f: os.path.join(t, f)
        # The latch models take inputs from the delayed_* nets of $setuphold,
        # which iverilog does not drive.  Use the pins; drop the checks.
        m = open(pdk + "/verilog/sg13cmos5l_stdcell.v").read()
        m = re.sub(r"\n[^\n]*(wire delayed_|\$(setuphold|recrem|width))[^\n]*", "", m).replace("delayed_", "")
        open(P("cells.v"), "w").write(m)
        # iverilog reads the dots in flattened names as hierarchy
        v = open(a.netlist).read()
        ids, timeless = {}, set()
        def ren(g):
            n = g.group(2).strip().lstrip("\\")
            if "_tie" in g.group(1) or "_fill" in g.group(1) or "_decap" in g.group(1): timeless.add(n)
            return f"{g.group(1)} {ids.setdefault(n, f'u{len(ids)}')} "
        v = re.sub(r"\b(%s\w+)\s+(\\\S+\s+|\w+\s*)(?=\()" % LIB, ren, v)
        # It cannot annotate wires between cells on a net that is one bit of a port
        bits = set()
        v = re.sub(r"\(\s*(uo_out|uio_out)\[(\d+)\]\s*\)", lambda g: bits.add(g.groups()) or f"({g.group(1)}__{g.group(2)})", v)
        ports = re.search(r"\bmodule tt_um.*?;", v, re.S)
        decl = [m for m in re.finditer(r"\boutput\s*\[[^;]*;", v[ports.end():])][-1].end() + ports.end()
        v = v[:decl] + "".join(f"\n  wire {n}__{b}; assign {n}[{b}] = {n}__{b};" for n, b in sorted(bits)) + v[decl:]
        open(P("net.v"), "w").write(v)
        for c, lf in CORNERS.items():
            env = dict(os.environ, NETLIST=os.path.abspath(a.netlist), SDF=P("raw.sdf"), SPEF=os.path.abspath(spef[c]) if c in spef else "",
                       LIB=f"{pdk}/lib/sg13cmos5l_stdcell_{lf}.lib")
            r = subprocess.run([a.sta, "-no_splash", "-no_init", "-exit", HERE + "/sdf.tcl"], env=env, capture_output=True, text=True)
            if not os.path.exists(P("raw.sdf")): sys.exit("ERROR: no SDF\n" + r.stdout + r.stderr)
            raw = open(P("raw.sdf")).read(); os.remove(P("raw.sdf"))
            raw = re.sub(r"\n( *)\(TIMINGCHECK.*?\n\1\)", "", raw, flags=re.S)
            if c not in spef:  # no wires: drop the interconnect cell, it would be left empty
                raw = re.sub(r"\n \(CELL\n  \(CELLTYPE \"tt_um.*?\n \)", "", raw, count=1, flags=re.S)
            for mode, (kc, kd) in {"nominal": (1, 1), "skewed": (a.early, a.late), "reverse": (a.late, a.early)}.items():
                out, k, hits = [], 1, 0
                for l in raw.split("\n"):
                    if re.match(r"\s*\((VOLTAGE|PROCESS|TEMPERATURE|DIVIDER)", l): continue
                    g = re.match(r"(\s*\(INSTANCE) (\S+)\)$", l)
                    if g:
                        n = g.group(2).replace("\\", "")
                        if n not in ids: sys.exit(f"ERROR: SDF instance {n} not in netlist")
                        k = kc if CONTROL.search(n) else kd; hits += 1
                        l = f"{g.group(1)} {ids[n]})"
                    elif "INTERCONNECT" in l:
                        g = re.match(r"(\s*\(INTERCONNECT) (\S+) (\S+) (.*)", l)
                        def pin(s):
                            s = s.replace("\\", "")
                            i, _, p = s.rpartition("/")
                            return f"{ids[i]}.{p}" if i else s
                        l = f"{g.group(1)} {pin(g.group(2))} {pin(g.group(3))} {g.group(4)}"
                        # iverilog cannot annotate wires at vector ports
                        if c not in spef or "/" not in g.group(2) or "/" not in g.group(3): continue
                    l = re.sub(r"\((-?[\d.]+)::(-?[\d.]+)\)", lambda g: "(%.4f)" % (max(0, float(g.group(2))) * k), l)
                    out.append(l)
                if hits != len(ids) - len(timeless): sys.exit(f"ERROR: {hits} SDF cells for {len(ids)} instances, {len(timeless)} of them delayless")
                sdf = P(f"{c}_{mode}.sdf")
                open(sdf, "w").write("\n".join(out))
                # Synchronous at the slowest ring, which must work, and from the pin
                for name, sel, tune, poke in (("4-phase", 0, 7, 0), ("MOUSETRAP", 1, 7, 0), ("Click", 2, 7, 0), ("sync", 3, a.tune, 0), ("sync/pin", 3, 0, 0),
                                              ("4-ph/poke", 0, 7, 1), ("MT/poke", 1, 7, 1), ("Clk/poke", 2, 7, 1), ("sync/poke", 3, a.tune, 1)):
                  for ack in ([] if poke else a.ack) + (["free"] if poke or not a.no_free else []):
                    exe = P(f"sim_{c}_{mode}_{sel}_{tune}_{poke}_{ack}")
                    cmd = (["iverilog", "-g2012", "-gspecify", *(["-ginterconnect"] if c in spef else []),
                                        "-s", "tb_flow", *(["-Ptb_flow.FREE=1"] if ack == "free" else [f"-Ptb_flow.ACK={ack}"]), f"-Ptb_flow.N={a.n}",
                                        f"-Ptb_flow.SEL={sel}", f"-Ptb_flow.TUNE={tune}", f"-Ptb_flow.POKE={poke}",
                                        f'-DSDF="{sdf}"', "-o", exe, P("net.v"), P("cells.v"),
                                        pdk + "/verilog/sg13cmos5l_udp.v", HERE + "/../test/tb_flow.v"])
                    jobs.append((c, mode, name, ack, exe, cmd))
        def sim(j):
            r = subprocess.run(j[5], capture_output=True, text=True)
            return r if r.returncode else subprocess.run([j[4]], capture_output=True, text=True, timeout=900)
        with concurrent.futures.ThreadPoolExecutor(max(1, (os.cpu_count() or 2) // 2)) as ex:
            for (c, mode, name, ack, exe, cmd), r in zip(jobs, ex.map(sim, jobs)):
                o = r.stdout + r.stderr
                if "SDF ERROR" in o or "SDF WARN" in o: sys.exit("ERROR: annotation failed\n" + o[:2000])
                ok = "\nPASS" in "\n" + o
                bad += not ok
                print(f"{name:10}{c} {mode:8}" + (" free-running" if ack == "free" else ""), *[l for l in o.split("\n") if l.startswith(("PASS", "FAIL", "on-chip error"))] or [o[-300:]])
    print("SIMULATION " + ("FAILED" if bad else "PASSED"))
    sys.exit(bool(bad))
main()
