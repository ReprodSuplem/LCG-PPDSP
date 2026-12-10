# ppdsp_ins_sens.py -- instance generator for the T-ASE sensitivity study.
# Re-uses ppdsp_ins_arg.py unchanged and varies exactly one factor at a time:
#   seed  : random seed of the request sampler           (default 42)
#   rho   : total request demand = rho * |T| * c          (default 1.5)
#   lam   : revenue level, p_r scaled by lam              (default 1.0)
# With seed=42, rho=1.5, lam=1.0 the output is byte-identical to ppdsp_ins_arg.py (checked by run_sens.sh).
#
# Usage: python ppdsp_ins_sens.py <file.vrp> <outDir> <k_nn> <seed> <rho> <lam>
import os
import sys
import random as _random

import ppdsp_ins_arg as G


class _ScaledRandom:
    """Proxy for the `random` module inside ppdsp_ins_arg: every call is delegated, except that
    the revenue noise factor xi ~ U(0.9, 1.1) is multiplied by lam. Draw order is unchanged."""
    def __init__(self, lam):
        self.lam = lam

    def uniform(self, a, b):
        return self.lam * _random.uniform(a, b)

    def __getattr__(self, name):
        return getattr(_random, name)


def main():
    if len(sys.argv) != 7:
        print(__doc__ or "usage: ppdsp_ins_sens.py <file.vrp> <outDir> <k_nn> <seed> <rho> <lam>")
        sys.exit(1)
    vrp, out, k, seed, rho, lam = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4]), float(sys.argv[5]), float(sys.argv[6])
    os.makedirs(out, exist_ok=True)
    G.random = _ScaledRandom(lam)
    _random.seed(seed)

    k_veh, capacity, demands_pool = G.extract_cvrp_meta(vrp)
    target = int(k_veh * capacity * rho)
    coords, name = G.read_cvrp_coords(vrp)
    G.write_nodes_csv(coords, name, outDir=out)
    G.gen_adj_matrs(coords, start_k=k, sizeOfGList=1, skip=1, instance_name=name, outDir=out)
    G.gen_vehic_caps(k_veh, capacity, name, outDir=out)
    reqs = G.gen_request_list(coords, demands_pool, target, seed=seed)
    n = G.write_request_csvs(reqs, name, outDir=out)
    print(f"{name} k={k} seed={seed} rho={rho} lam={lam} -> {n} requests")


if __name__ == "__main__":
    main()
