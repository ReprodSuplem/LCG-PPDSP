# Two-stage method of Qiu et al. transferred to the location-based PPDSP

Row "Two-stage Qiu et al." of Table VII (Section VI-D7).

- `qiu_stage1.cpp` — stage 1: enumerates every elementary single-vehicle route (depot, customers over arcs of G, depot; each location at most once) with every feasible choice of served requests (pickup before delivery, onboard load at most c; a request picked up at f(r) is delivered at g(r) later on the route) and keeps the cheapest route for each set of served requests. No time windows or duration limits exist in our setting, so no time-based pruning applies. The time limit is enforced with the program's own monotonic clock, measured from the start of the enumeration.
- `setpack.py` — stage 2: maximum-profit set packing over the stage-1 columns with Gurobi (each request in at most one column, at most |T| columns).
- `export_inst.py` — writes an instance in the plain format read by `qiu_stage1`, with the same rounding and shortest-path costs as `ppdsp_ins_gen.py`.
- `brute_check.py`, `tiny/` — validation: on six random instances with seven locations and five requests, stage 1 + stage 2 reproduce the optimum of this independent brute-force solver.
- `run_twostage.sh <instance_dir> <root> <k> [time_limit]` — runs one instance.
- `twostage_27_summary.csv` — results on the 27 instances of Table VII (one thread, 3600 s each): stage 1 did not finish on any instance; the file gives the number of search states, closed routes and distinct request sets at the time limit, and peak memory.
