"""Run gls_proto on several small instances in parallel (one process each). Usage: python run_gls_batch.py SECONDS"""
import sys, subprocess, json, glob, os
secs = sys.argv[1] if len(sys.argv) > 1 else "0"
RUNS = [(376, 6), (749, 3), (575, 4), (181, 3), (170, 3), (46, 3), (119, 4), (615, 3), (563, 3)]
if __name__ == "__main__":
    procs = [subprocess.Popen([sys.executable, "gls_proto.py", str(f), str(n), secs, "0"],
                              stdout=open(f"gls_{f}_{n}_0.log", "w"), stderr=subprocess.STDOUT) for f, n in RUNS]
    for p in procs:
        p.wait()
    print("| file | N | pieces | BLF density | GLS density | gain (pp) | gap violations |")
    print("|---|---|---|---|---|---|---|")
    for f, n in RUNS:
        try:
            r = json.load(open(f"gls_{f}_{n}_0.json"))
            print(f"| {f:03d} | {n} | {r['pieces']} | {r['blf_density']*100:.1f}% | {r['final_density']*100:.1f}% | {(r['final_density']-r['blf_density'])*100:+.1f} | {r['gap_violations']} |")
        except Exception as e:
            print(f"| {f:03d} | {n} | failed: {e} |")
