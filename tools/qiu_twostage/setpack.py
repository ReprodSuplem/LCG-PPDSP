#!/usr/bin/env python3
# Stage 2 of the two-stage method: maximum-profit set packing of the stage-1 columns
# (each request in at most one column, at most |T| columns). Usage: setpack.py <inst.txt> <routes.txt> [time_limit]
import sys, gurobipy as gp
from gurobipy import GRB
inst, routes = sys.argv[1], sys.argv[2]; tl = float(sys.argv[3]) if len(sys.argv) > 3 else 3600
N, T, C, R, M = map(int, open(inst).readline().split())
cols = []
for line in open(routes):
    a = list(map(int, line.split())); cols.append((a[0], a[3:3 + a[2]]))
m = gp.Model(); m.Params.Threads = 1; m.Params.TimeLimit = tl; m.Params.OutputFlag = 0
z = m.addVars(len(cols), vtype=GRB.BINARY)
m.setObjective(gp.quicksum(cols[i][0] * z[i] for i in range(len(cols))), GRB.MAXIMIZE)
cover = [[] for _ in range(R)]
for i, (_, rs) in enumerate(cols):
    for r in rs: cover[r].append(i)
for r in range(R):
    if len(cover[r]) > 1: m.addConstr(gp.quicksum(z[i] for i in cover[r]) <= 1)
m.addConstr(z.sum() <= T)
m.optimize()
best = round(m.ObjVal) if m.SolCount else 0
print(f"STAGE2 status={m.Status} columns={len(cols)} obj={best} bound={m.ObjBound:.0f} time={m.Runtime:.2f}s")
