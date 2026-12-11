#!/usr/bin/env python3
# Export one PPDSP instance (same reading rules as ppdsp_ins_gen.PPDSP_reform.readCSV)
# to a plain text file for qiu_stage1. Usage: export_inst.py <inst_dir> <name> <knn> <out.txt>
import sys, os, csv, math, glob
def rnd(x): return int((x * 2 + 1) // 2)          # my_round_int (half up)
d, name, knn, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
veh = glob.glob(os.path.join(d, f"vehicleInfo*_{name}.csv")); req = glob.glob(os.path.join(d, f"requestInfo*_{name}.csv"))
assert len(veh) == 1 and len(req) == 1, (veh, req)
rows = list(csv.reader(open(veh[0])))[1:]
T = len(rows); cap = rnd(float(rows[0][1])); cf = float(rows[0][2]); assert cf == 1.0
coords = [list(map(float, r)) for r in csv.reader(open(os.path.join(d, f"2DNode_{name}.csv")))]
adj = [[rnd(float(v)) for v in r] for r in csv.reader(open(os.path.join(d, f"adjMatrx{knn}_{name}.csv")))]
N = len(coords); INF = 999999
L = [[INF if adj[i][j] == 0 else (0 if adj[i][j] == 2 else rnd(math.dist(coords[i], coords[j]))) for j in range(N)] for i in range(N)]
for i in range(N):                                    # same loop order as PPDSP_reform.floyd
    for j in range(N):
        for k in range(N):
            L[j][k] = min(L[j][k], L[j][i] + L[i][k])
R = [[rnd(float(v)) for v in r[:4]] for r in csv.reader(open(req[0]))]   # [p, q, f, g]
arcs = [(i, j) for i in range(N) for j in range(N) if i != j and adj[i][j] != 0]
with open(out, "w") as f:
    f.write(f"{N} {T} {cap} {len(R)} {len(arcs)}\n")   # depot = N-1
    for p, q, a, b in R: f.write(f"{p} {q} {a} {b}\n")
    for i, j in arcs: f.write(f"{i} {j} {L[i][j]}\n")
print(f"{name} k={knn}: |V|={N} |T|={T} c={cap} |R|={len(R)} |E|={len(arcs)}")
