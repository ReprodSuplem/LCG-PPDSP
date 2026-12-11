# Structural Lazy Clause Generation for the Profit-Maximizing Pickup and Delivery Selection Problem

Code accompanying the paper *Structural Lazy Clause Generation for the Profit-Maximizing Pickup and Delivery Selection Problem* (revised version). The repository contains the instance generator, the eight solver configurations of the computational study, the patch to `UWrMaxSat` that embeds the capacity refinement loop, the additional baselines, and the verification tools.

Equation, algorithm, section and table numbers below refer to the revised manuscript.

## Contents

| Path | Purpose | Paper |
|---|---|---|
| `ppdsp_ins_arg.py` | Generates an instance (graph, fleet, requests) from a CVRPLib `.vrp` file | Sec. VI-A |
| `ppdsp_ins_gen.py`, `ppdsp_utils.py` | Instance reader, variable indexing, model decoding and route evaluation | Sec. III, V |
| `ppdsp_mip.py` | Gurobi models and callbacks: `static`, `hybrid-path/node`, `full-path/node` | Eqs. (1)–(11), Alg. 1 |
| `ppdsp_cpsat.py` | OR-Tools CP-SAT model | Sec. VI-B |
| `ppdsp_maxsat.py` | Weighted partial MaxSAT encoding with order literals; writes the `.wcnf` and `.meta` files and calls the patched solver | Eqs. (12)–(21) |
| `ppdsp_main.py` | Runs one instance with one configuration | Sec. VI-B |
| `ppdsp_run_exp.py` | Generates the 222 instances and runs the eight configurations on each (1776 runs) | Sec. VI |
| `ppdsp_results.py` | Parses the `.out` logs into a per-run summary (`ppdsp_results.csv`) | Sec. VI-C |
| `make_latex_tables.py`, `make_supplementary.py`, `figDataClas.py`, `plot_gap.tex` | Tables, supplementary tables and Fig. 1 from `ppdsp_results.csv` | Sec. VI-D |
| `UWrMaxSat-SCIP-MaxPre/` | Source tree of `UWrMaxSat` 1.6.0 (COMiniSatPS, MaxPre, SCIP) with our modifications; the refinement loop is in `code/uwrmaxsat/PPDSP_utils.cc` and `MsSolver.cc` | Alg. 1, Alg. 2, Eqs. (22)–(23) |
| `patches/uwrmaxsat_ppdsp.patch` | The same modifications as a patch against the unmodified `uwrmaxsat` directory | Sec. VI-B |
| `tools/verification/` | Independent verifier, exhaustive enumerator, small-instance cross-check, log analysis | Sec. VI-D1, VI-D4, VI-D5 |
| `tools/baselines/` | Eager capacity encoding (`ppdsp_swc.py`) and external refinement loop with RC2 (`ppdsp_rc2.py`, `ppdsp_cegar_py.py`) | Sec. VI-D7, Table VII |
| `tools/qiu_lc/` | Adaptation of the exact method of Qiu et al. (EJOR 2017) to our model: branch and bound over the sequence of visited locations | Sec. VI-D7, Table VII |
| `tools/qiu_twostage/` | The original two-stage method of Qiu et al. (route enumeration, then set packing) transferred to our model, with its results on the 27 instances | Sec. VI-D7, Table VII |
| `tools/sensitivity/` | Instance variants and runs of the sensitivity study | Sec. VI-D8, Table VIII |

## Requirements

- Python 3.10 or later with the packages in `requirements.txt`. The reported runs used `gurobipy` 13.0.1, `ortools` 9.15 and `python-sat` 1.8.dev24; `requirements.txt` gives minimum versions.
- A Gurobi license (for the MIP configurations).
- To build the solver: `g++`, `make`, `cmake`, `zlib` and `gmp` development files, and the Gurobi C++ library. The patched `Makefile` links Gurobi from `GUROBI_HOME` (default `/opt/gurobi1303/linux64`, any Gurobi 13 installation works); set `GUROBI_HOME` to your installation. The library is only linked: `PPDSP_utils.cc` contains a time-window check (`checkTimeWindow`) prepared for a future extension, whose call is commented out; no reported run uses Gurobi inside the MaxSAT solver.

## Building the patched UWrMaxSat

```bash
cd UWrMaxSat-SCIP-MaxPre
./code/starexec_build          # builds COMiniSatPS, MaxPre, SCIP and uwrmaxsat; puts the binary in bin/
export PATH=$PWD/bin:$PATH     # ppdsp_maxsat.py calls `uwrmaxsat` unless PPDSP_MAXSAT_BIN is set
```

To start instead from an unmodified copy of the same `UWrMaxSat-SCIP-MaxPre` package, apply the patch from its `code/` directory with `patch -p0 < /path/to/LCG-PPDSP/patches/uwrmaxsat_ppdsp.patch`.

The modifications (Section VI-B and Algorithm 2) are:

1. every model that the solver could adopt as an incumbent, including the first model, is decoded and checked by Algorithm 1; if a truck is overloaded, the clauses (22) or (23) are added for all trucks without restarting the solver, and the model is discarded;
2. all variables `x`, `y` and `nu` are frozen against elimination by the preprocessor (setting `PPDSP_FREEZE=0` disables this; used only for the ablation of Section VI-D9);
3. the time limit (`-ppdsp-time`) is wall-clock time measured from the start of the search, after the formula has been read, and a run that reaches it is never reported as optimal;
4. the current lower bound is logged with a time stamp (`c [PPDSP-LB]` lines).

`ppdsp_maxsat.py` runs the solver as

```
uwrmaxsat -no-bin -no-sat -no-par -no-scip -ppdsp-cut-type={path|order} -ppdsp-time=3600 -ppdsp-lastY=<id> -ppdsp=<file.meta> <file.wcnf>
```

`-no-bin` keeps the solver in core-guided (OLL) search, `-no-scip -no-par` disable the SCIP hybrid, and `-no-sat` only changes the output format. MaxPre preprocessing is not enabled.

## Instances

The CVRPLib files are not included. Download the Set A, B and P instances listed in `ppdsp_run_exp.py` (for example from <https://galgos.inf.puc-rio.br/cvrplib/en/instances>) into the repository root. Then

```bash
python ppdsp_ins_arg.py P-n22-k8.vrp . 42 3     # <file.vrp> <outDir> <seed> <k>
```

writes `2DNode_*.csv`, `adjMatrx<k>_*.csv`, `vehicleInfo*_*.csv` and `requestInfo<|R|>_*.csv`. All reported instances use seed 42 and `k` in {3, 4, 5}. The generated instances are also provided in the supplementary archive.

## Running

One instance, one configuration (`<reqs>` is the number in the `requestInfo` file name):

```bash
python ppdsp_main.py mip   P-n22-k8 35 --knn 3 --mip_strategy static               --time 3600   # static
python ppdsp_main.py mip   P-n22-k8 35 --knn 3 --mip_strategy hybrid --cut_type path --time 3600 # hybrid-path
python ppdsp_main.py mip   P-n22-k8 35 --knn 3 --mip_strategy hybrid --cut_type node --time 3600 # hybrid-node
python ppdsp_main.py mip   P-n22-k8 35 --knn 3 --mip_strategy full   --cut_type path --time 3600 # full-path
python ppdsp_main.py mip   P-n22-k8 35 --knn 3 --mip_strategy full   --cut_type node --time 3600 # full-node
python ppdsp_main.py cpsat P-n22-k8 35 --knn 3                                       --time 3600 # CP-SAT
python ppdsp_main.py sat   P-n22-k8 35 --knn 3 --cut_type path                       --time 3600 # MaxSAT-path
python ppdsp_main.py sat   P-n22-k8 35 --knn 3 --cut_type order                      --time 3600 # MaxSAT-order
```

All runs use one thread. Each run writes a `.out` log; the MaxSAT runs also write `.wcnf` and `.meta` files.

All 1776 runs: `python ppdsp_run_exp.py` (eight runs in parallel by default, `MAX_WORKERS`), then `python ppdsp_results.py` for a per-run summary. With 3600 s per run this takes about ten days on one machine.

Environment variables:

| Variable | Effect |
|---|---|
| `PPDSP_MAXSAT_BIN` | Path of the patched solver (default `uwrmaxsat` on `PATH`) |
| `PPDSP_FREEZE=0` | Disables variable freezing (ablation only) |
| `PPDSP_DUMP_SOL=1` | MIP and CP-SAT write the final solution as `<instance>.sol.json` after solving, for the independent verifier |

## Verification and additional experiments

- `tools/verification/independent_verifier.py` checks a solution against the MIP model (1)–(9) without using any solver code: arcs in `E`, depot closure, degrees, no subtours, pickup before delivery, capacity, and the objective. It reads MaxSAT logs with their `.meta` files, MIP/CP-SAT route lines, or `.sol.json` files.
- `tools/verification/exact_enumerator.py` computes optima of small instances by enumeration, independently of the solvers; `run_small_crosscheck_v3.py` truncates instances to 5–8 requests and compares the six methods with it (Section VI-D1). The 64 instances of Section VI-D1 use the default eight roots with `--m_values 5,6,7,8 --k_values 3,5 --time 300 --methods maxsat_order,maxsat_path,static,cpsat,eager_swc,qiu_lc` (build `tools/qiu_lc` first and pass `--qiu_lc_bin`).
- `tools/verification/analyze_production.py` verifies all runs and extracts fleet statistics, times to target and the primal and dual trajectories. The results of Section VI were computed with it: MaxSAT dual bounds come from the time-stamped `c [PPDSP-LB]` lines, converted to profit bounds $W_{\text{rev}} - LB$. A MaxSAT model line consisting only of `v` is the empty solution (profit 0).
- `tools/baselines/ppdsp_swc.py --help`, `tools/baselines/ppdsp_rc2.py --help`: the eager encoding and the external refinement loop of Table VII. `tools/qiu_lc`: build with `make`; usage is described at the top of `qiu_lc_ppdsp.cpp`. `tools/qiu_twostage`: see its `README.md`.
- `tools/sensitivity/run_sens.sh` (Section VI-D8, Table VIII): regenerates the eight roots of Section VI-D7 under five generator variants and runs MaxSAT-order and static (160 runs). It first checks that the generator reproduces the benchmark instances with the published setting.

## License

MIT, see `LICENSE`. The solver directories contain third-party code under their own licenses (`UWrMaxSat`, COMiniSatPS, MaxPre, SCIP).
