#!/usr/bin/env python3
# ppdsp_rc2.py
# External CEGAR MaxSAT baseline using PySAT RC2 / RC2Stratified.
#
# Supports:
#   --mode incremental    : single RC2 instance, add_clause() between compute() calls
#   --mode rebuild        : append cuts to WCNF and reconstruct RC2 each iteration
#   --cut_type order|path : Eq. (23) order cuts or Eq. (22) path cuts
#   --solver g4           : PySAT SAT backend (default: g4 / Glucose 4)
#
# Output log format (100% compatible with ppdsp_results.py):
#   c [Elapsed time] X s
#   c Found solution: N
#   c [PPDSP-LB] t lb
#   s OPTIMUM FOUND                 (only when optimality is genuinely proven before timeout)
#   c [UWrMaxSAT] Timeout reached.  (when wall-clock time limit is hit)
#   c [PPDSP-WALL] X s
#   v <positive x/y literals <= lastY>
#   [UWrMaxSAT] OBJ: M
#   [UWrMaxSAT] BOUND: B

import argparse
import glob
import os
import sys
import threading
import time
from typing import List, Optional, Sequence, Tuple

from pysat.examples.rc2 import RC2, RC2Stratified
from pysat.formula import WCNF

from ppdsp_maxsat import PPDSP_MaxSAT
from ppdsp_utils import PPDSP_utils
from ppdsp_cegar_py import (
    check_and_generate_cuts,
    compute_model_penalty,
    compute_total_revenue,
    get_homogeneous_vehicle_groups,
)


class _RC2Timeout(Exception):
    """Internal exception raised immediately when wall-clock timeout interrupts SAT."""


def _auto_detect_num_vehs(pdp_name: str) -> Optional[int]:
    pattern = f"vehicleInfo*_{pdp_name}.csv"
    matches = sorted(glob.glob(pattern))
    if not matches:
        return None
    filename = os.path.basename(matches[0])
    num_str = filename.replace("vehicleInfo", "").split("_")[0]
    try:
        return int(num_str)
    except ValueError:
        return None


def build_base_ppdsp_wcnf(
    pdp_name: str,
    num_reqs: int,
    num_vehs: int,
    capacity: int,
    knn: int,
    cut_type: str,
) -> PPDSP_MaxSAT:
    """
    Construct the EXACT same base WCNF as PPDSP_MaxSAT.genMaxsatFormular(),
    purely in memory (no .wcnf/.meta disk writes, avoiding race conditions under
    parallel execution).
    """
    inst = PPDSP_MaxSAT(
        pdpName=pdp_name,
        num_reqs=num_reqs,
        num_vehs=num_vehs,
        capacity=capacity,
        knn=knn,
        cut_type=cut_type,
    )
    # Match PPDSP_MaxSAT.genMaxsatFormular() step-for-step so every variable ID
    # and hard/soft clause is identical to ppdsp_maxsat.py.
    inst.genXVarList()
    inst.genYVarList()
    inst.genNuVarList()

    inst.genSoftClause()
    inst.genHardClauseForSelection()
    inst.genHardClauseForPickupLinkage()
    inst.genHardClauseForDropoffLinkage()
    inst.genHardClauseForFlowBalance()
    inst.genHardClauseForDegreeConstraint()

    inst.genHardClauseForDomainTransitive()
    inst.genHardClauseForEq7()
    inst.genHardClauseForEq8()

    inst.genHardClauseFoRec() if inst.knn == 0 else inst.genHardClauseForKnn()
    inst.genHardClauseForSbc()
    inst.genHardClauseForEVP()

    inst.wcnf.extend(inst.cnf)
    PPDSP_utils.buildVarIndexMap(inst)
    return inst


def probe_freeze_support(oracle, solver_name: str) -> Tuple[bool, str]:
    """
    Inspect a PySAT SAT oracle object to report whether variable freezing is
    exposed in the installed python-sat version.
    """
    for attr in ("set_frozen", "freeze"):
        if hasattr(oracle, attr) and callable(getattr(oracle, attr)):
            return True, f"method '{attr}' exposed on oracle"
    inner = getattr(oracle, "solver", None)
    if inner is not None:
        for attr in ("set_frozen", "freeze"):
            if hasattr(inner, attr) and callable(getattr(inner, attr)):
                return True, f"method '{attr}' exposed on oracle.solver"

    s_low = solver_name.lower()
    if s_low.startswith(("g3", "g4", "m22", "mgh", "mc", "lgl")):
        note = (
            "PySAT Python API exposes no freeze/set_frozen method; "
            f"backend '{solver_name}' is a core CDCL solver without BVE variable elimination, "
            "so x/y/nu variables cannot be eliminated during incremental add_clause()."
        )
    elif s_low.startswith("cd"):
        note = (
            "PySAT Python API exposes no freeze/set_frozen method; "
            f"backend '{solver_name}' (CaDiCaL) performs inprocessing BVE internally and relies on "
            "automatic clause restoration when new clauses touch eliminated variables."
        )
    else:
        note = (
            "PySAT Python API exposes no freeze/set_frozen method for "
            f"backend '{solver_name}'."
        )
    return False, note


class _Logger:
    """Dual stdout + log file writer with immediate flush."""

    def __init__(self, log_path: Optional[str]):
        self.log_path = log_path
        self._fp = open(log_path, "w", encoding="utf-8") if log_path else None

    def write(self, msg: str) -> None:
        print(msg, flush=True)
        if self._fp is not None:
            self._fp.write(msg + "\n")
            self._fp.flush()

    def close(self) -> None:
        if self._fp is not None:
            self._fp.close()
            self._fp = None


class _TrackerState:
    """Shared wall-clock, lower-bound, and primal-incumbent tracking state."""

    def __init__(
        self,
        inst: PPDSP_MaxSAT,
        total_revenue: int,
        identical_vehicles: List[List[int]],
        time_limit: float,
        lb_prt_sec: float,
        logger: _Logger,
    ):
        self.inst = inst
        self.total_revenue = total_revenue
        self.identical_vehicles = identical_vehicles
        self.time_limit = float(time_limit)
        self.lb_prt_sec = float(lb_prt_sec)
        self.logger = logger

        self.start_time = time.monotonic()
        self.timed_out = False

        self.best_lb: int = 0
        self.last_prt_lb: int = -1
        self.last_prt_time: float = -1e18

        self.best_penalty: Optional[int] = None
        self.best_obj: Optional[int] = None
        self.best_xy_model: Optional[List[int]] = None
        self.best_time: Optional[float] = None

        self.total_cuts: int = 0
        self.total_cut_lits: int = 0
        self.cegar_iters: int = 0
        self.core_count: int = 0

    def elapsed(self) -> float:
        return time.monotonic() - self.start_time

    def remaining(self) -> float:
        return self.time_limit - self.elapsed()

    def is_timeout(self) -> bool:
        if self.timed_out:
            return True
        if self.time_limit > 0 and self.elapsed() >= self.time_limit:
            self.timed_out = True
            return True
        return False

    def record_lb(self, candidate_lb: int, force: bool = False, allow_equal: bool = False) -> None:
        if candidate_lb is None:
            return
        if candidate_lb > self.best_lb:
            self.best_lb = int(candidate_lb)
        now = self.elapsed()
        should_print = (
            (self.best_lb > self.last_prt_lb)
            or (allow_equal and self.best_lb >= self.last_prt_lb)
        )
        if not should_print:
            return
        if force or (now - self.last_prt_time >= self.lb_prt_sec) or self.last_prt_lb < 0:
            self.logger.write(f"c [PPDSP-LB] {now:.2f} {self.best_lb}")
            self.last_prt_lb = self.best_lb
            self.last_prt_time = now

    def record_feasible_model(self, xy_model: List[int]) -> bool:
        """
        Record a capacity-feasible xy_model if it strictly improves incumbent penalty.
        Emits exact two-line format matched by ppdsp_results.py.
        """
        penalty, obj, _, _ = compute_model_penalty(self.inst, xy_model, self.total_revenue)
        if self.best_penalty is None or penalty < self.best_penalty:
            t_now = self.elapsed()
            self.best_penalty = penalty
            self.best_obj = obj
            self.best_xy_model = list(xy_model)
            self.best_time = t_now
            self.logger.write(f"c [Elapsed time] {t_now:.2f} s")
            self.logger.write(f"c Found solution: {penalty}")
            return True
        return False

    def observe_intermediate_model(self, raw_model: Optional[Sequence[int]]) -> None:
        """
        Read-only observer for intermediate SAT models (e.g., at stratum completion
        inside RC2Stratified). Does NOT inject any cuts; if the intermediate model
        happens to be capacity-feasible, records it as an anytime primal incumbent.
        """
        if not raw_model:
            return
        try:
            violated, _, xy_model = check_and_generate_cuts(
                self.inst,
                raw_model,
                cut_type="path",
                enable_broadcast=False,
                identical_vehicles=self.identical_vehicles,
            )
            if not violated:
                self.record_feasible_model(xy_model)
        except Exception:
            pass


def _install_interruptible_oracle_solve(oracle, tracker: _TrackerState) -> None:
    """
    Wrap oracle.solve(...) so that:
      1) It invokes oracle.solve_limited(..., expect_interrupt=True) when available,
         enabling true asynchronous C++ interruption from threading.Timer.
      2) Whenever interrupted (result is None) or wall-clock limit is reached,
         it raises _RC2Timeout immediately so RC2 NEVER misinterprets an interrupted
         SAT call as UNSAT (which would falsely inflate self.cost / LB).
    """
    orig_solve = oracle.solve
    has_limited = hasattr(oracle, "solve_limited") and callable(oracle.solve_limited)
    orig_limited = oracle.solve_limited if has_limited else None

    def _safe_solve(assumptions=None):
        if tracker.is_timeout():
            raise _RC2Timeout()
        # Reset any residual conflict/propagation budgets left behind by RC2 core
        # minimization (minz). PySAT Solver exposes conf_budget(-1) and prop_budget(-1).
        if hasattr(oracle, "conf_budget") and callable(oracle.conf_budget):
            oracle.conf_budget(-1)
        if hasattr(oracle, "prop_budget") and callable(oracle.prop_budget):
            oracle.prop_budget(-1)
        if has_limited:
            if assumptions is None:
                res = orig_limited(expect_interrupt=True)
            else:
                res = orig_limited(assumptions=assumptions, expect_interrupt=True)
        else:
            if assumptions is None:
                res = orig_solve()
            else:
                res = orig_solve(assumptions=assumptions)
        if res is None or tracker.is_timeout():
            tracker.timed_out = True
            raise _RC2Timeout()
        return res

    oracle.solve = _safe_solve


def _make_tracked_rc2_class(use_strat: bool):
    """
    Create a lightweight RC2 / RC2Stratified subclass that:
      1) Wraps oracle.solve for sound hard wall-clock interruption (_RC2Timeout).
      2) Tracks self.cost in process_core() and emits throttled `c [PPDSP-LB]`.
      3) Ensures repeated compute() calls after all strata finish (self.done == True)
         always re-solve via RC2.compute(self) across all python-sat versions.
      4) Read-only observes intermediate stratum models for anytime feasible incumbents.
    """
    BaseCls = RC2Stratified if use_strat else RC2

    class TrackedRC2(BaseCls):
        def __init__(self, formula, tracker: _TrackerState, **kwargs):
            self._tracker = tracker
            self._installed_wrapper = False
            super().__init__(formula, **kwargs)
            self._ensure_oracle_wrapped()
            if hasattr(self, "cost") and self.cost is not None:
                self._tracker.record_lb(int(self.cost), force=False)

        def _ensure_oracle_wrapped(self):
            if not self._installed_wrapper and getattr(self, "oracle", None) is not None:
                _install_interruptible_oracle_solve(self.oracle, self._tracker)
                self._installed_wrapper = True

        def compute(self):
            self._ensure_oracle_wrapped()
            if self._tracker.is_timeout():
                raise _RC2Timeout()
            if use_strat and getattr(self, "done", False):
                # All strata already activated on an earlier CEGAR iteration;
                # invoke base RC2.compute() to re-solve with newly added hard cuts.
                return RC2.compute(self)
            return super().compute()

        def process_core(self):
            if self._tracker.is_timeout():
                raise _RC2Timeout()
            res = super().process_core()
            self._tracker.core_count += 1
            if hasattr(self, "cost") and self.cost is not None:
                self._tracker.record_lb(int(self.cost), force=False)
            if self._tracker.is_timeout():
                raise _RC2Timeout()
            return res

        def next_level(self):
            if getattr(self, "oracle", None) is not None:
                try:
                    m = self.oracle.get_model()
                    if m:
                        self._tracker.observe_intermediate_model(m)
                except Exception:
                    pass
            return super().next_level()

    return TrackedRC2


def _build_rc2_kwargs(
    mode: str,
    use_strat: bool,
    solver_name: str,
    adapt: bool,
    exhaust: bool,
    minz: bool,
    incr_oracle: bool,
) -> dict:
    kwargs = {
        "solver": solver_name,
        "adapt": adapt,
        "exhaust": exhaust,
        "incr": incr_oracle,
        "minz": minz,
        "verbose": 0,
    }
    if use_strat:
        if mode == "incremental":
            # CRITICAL SOUNDNESS GUARD for incremental CEGAR:
            # In incremental mode, hard capacity cuts are added AFTER earlier compute() calls.
            # BLO hardening (`blo='div'`) and UB-based hardening (`nohard=False`) permanently
            # harden soft selectors based on the relaxed (capacity-free) problem and can prune
            # the true optimal feasible solution once cuts arrive. Disabling both keeps
            # stratification 100% sound.
            kwargs["blo"] = "none"
            kwargs["nohard"] = True
        else:
            # In rebuild mode, each RC2 instance solves a fixed WCNF from scratch,
            # so standard RC2Stratified BLO and hardening are fully sound.
            kwargs["blo"] = "div"
            kwargs["nohard"] = False
    return kwargs


def _call_compute_with_timer(rc2_obj, tracker: _TrackerState):
    """Run rc2_obj.compute() under a hard wall-clock threading.Timer."""
    rem = tracker.remaining()
    if rem <= 0:
        tracker.timed_out = True
        return None

    def _on_timeout():
        tracker.timed_out = True
        oracle = getattr(rc2_obj, "oracle", None)
        if oracle is not None and hasattr(oracle, "interrupt"):
            try:
                oracle.interrupt()
            except Exception:
                pass
        if hasattr(rc2_obj, "interrupt"):
            try:
                rc2_obj.interrupt()
            except Exception:
                pass

    timer = threading.Timer(rem, _on_timeout)
    timer.daemon = True
    timer.start()
    try:
        model = rc2_obj.compute()
    except _RC2Timeout:
        tracker.timed_out = True
        model = None
    finally:
        timer.cancel()
        if not tracker.timed_out:
            oracle = getattr(rc2_obj, "oracle", None)
            if oracle is not None and hasattr(oracle, "clear_interrupt"):
                try:
                    oracle.clear_interrupt()
                except Exception:
                    pass

    if hasattr(rc2_obj, "cost") and rc2_obj.cost is not None:
        tracker.record_lb(int(rc2_obj.cost), force=False)
    return model


def _clone_wcnf_with_cuts(base_wcnf: WCNF, extra_hard_cuts: Sequence[Sequence[int]]) -> WCNF:
    w = WCNF()
    w.nv = base_wcnf.nv
    w.topw = base_wcnf.topw
    w.hard = [list(cl) for cl in base_wcnf.hard]
    w.hard.extend(list(cl) for cl in extra_hard_cuts)
    w.soft = [list(cl) for cl in base_wcnf.soft]
    w.wght = list(base_wcnf.wght)
    return w


def run_rc2_cegar(
    pdp_name: str,
    num_reqs: int,
    num_vehs: int,
    capacity: int = -1,
    knn: int = 3,
    cut_type: str = "order",
    mode: str = "incremental",
    solver_name: str = "g4",
    time_limit: float = 3600.0,
    lb_prt_sec: float = 10.0,
    use_strat: bool = True,
    adapt: bool = True,
    exhaust: bool = True,
    minz: bool = True,
    enable_broadcast: bool = True,
    log_file: Optional[str] = None,
) -> dict:
    """
    Execute external RC2 CEGAR loop (incremental or rebuild mode).
    Returns a summary dictionary with objective, lower bound, status, cuts, and runtime.
    """
    cut_type = cut_type.lower()
    mode = mode.lower()
    if cut_type not in ("path", "order"):
        raise ValueError(f"Invalid cut_type: {cut_type}")
    if mode not in ("incremental", "rebuild"):
        raise ValueError(f"Invalid mode: {mode}")

    if log_file is None:
        log_file = f"ppdsp_{pdp_name}_r{num_reqs}v{num_vehs}k{knn}_rc2_{mode}_{cut_type}.out"

    logger = _Logger(log_file)
    try:
        t_gen0 = time.monotonic()
        inst = build_base_ppdsp_wcnf(
            pdp_name=pdp_name,
            num_reqs=num_reqs,
            num_vehs=num_vehs,
            capacity=capacity,
            knn=knn,
            cut_type=cut_type,
        )
        t_gen = time.monotonic() - t_gen0

        total_revenue = compute_total_revenue(inst)
        identical_vehicles = get_homogeneous_vehicle_groups(inst.vehicleList)
        last_y = inst.getLastYVarID()

        logger.write(
            f"c [PPDSP-RC2] instance={pdp_name} reqs={num_reqs} vehs={num_vehs} "
            f"knn={knn} cut_type={cut_type} mode={mode} solver={solver_name} "
            f"strat={use_strat} adapt={adapt} exhaust={exhaust} minz={minz} "
            f"time_limit={time_limit}s"
        )
        logger.write(
            f"c [PPDSP-RC2] base_vars={inst.wcnf.nv} base_hard={len(inst.wcnf.hard)} "
            f"base_soft={len(inst.wcnf.soft)} W_rev={total_revenue} gen_time={t_gen:.3f}s"
        )

        tracker = _TrackerState(
            inst=inst,
            total_revenue=total_revenue,
            identical_vehicles=identical_vehicles,
            time_limit=time_limit,
            lb_prt_sec=lb_prt_sec,
            logger=logger,
        )

        TrackedCls = _make_tracked_rc2_class(use_strat=use_strat)
        rc2_kwargs = _build_rc2_kwargs(
            mode=mode,
            use_strat=use_strat,
            solver_name=solver_name,
            adapt=adapt,
            exhaust=exhaust,
            minz=minz,
            incr_oracle=False,
        )

        proven_optimal = False
        proven_unsat = False
        accumulated_cuts: List[List[int]] = []
        freeze_probed = False
        freeze_supported = False
        freeze_note = ""

        if mode == "incremental":
            wcnf_work = _clone_wcnf_with_cuts(inst.wcnf, [])
            with TrackedCls(wcnf_work, tracker=tracker, **rc2_kwargs) as rc2:
                freeze_supported, freeze_note = probe_freeze_support(rc2.oracle, solver_name)
                freeze_probed = True
                logger.write(
                    f"c [PPDSP-FREEZE-PROBE] solver={solver_name} "
                    f"freeze_api={freeze_supported} note={freeze_note}"
                )

                while not tracker.is_timeout():
                    tracker.cegar_iters += 1
                    model = _call_compute_with_timer(rc2, tracker)
                    if tracker.is_timeout():
                        break
                    if model is None:
                        proven_unsat = True
                        break

                    violated, new_cuts, xy_model = check_and_generate_cuts(
                        inst=inst,
                        full_model=model,
                        cut_type=cut_type,
                        enable_broadcast=enable_broadcast,
                        identical_vehicles=identical_vehicles,
                    )

                    if not violated:
                        # Optimal for relaxed problem H_cur and capacity-feasible -> globally optimal!
                        tracker.record_feasible_model(xy_model)
                        if tracker.best_penalty is not None:
                            tracker.record_lb(tracker.best_penalty, force=False)
                        proven_optimal = True
                        break

                    for cl in new_cuts:
                        rc2.add_clause(cl)
                        tracker.total_cuts += 1
                        tracker.total_cut_lits += len(cl)

                    if (
                        tracker.cegar_iters == 1
                        or tracker.total_cuts % 500 < len(new_cuts)
                    ):
                        logger.write(
                            f"c [PPDSP-DEBUG] iter {tracker.cegar_iters}, "
                            f"cuts {tracker.total_cuts}, lits {tracker.total_cut_lits}, "
                            f"lb {tracker.best_lb}"
                        )
        else:
            # rebuild mode: append cuts to WCNF and reconstruct RC2 each iteration
            while not tracker.is_timeout():
                tracker.cegar_iters += 1
                wcnf_iter = _clone_wcnf_with_cuts(inst.wcnf, accumulated_cuts)
                try:
                    with TrackedCls(wcnf_iter, tracker=tracker, **rc2_kwargs) as rc2:
                        if not freeze_probed:
                            freeze_supported, freeze_note = probe_freeze_support(rc2.oracle, solver_name)
                            freeze_probed = True
                            logger.write(
                                f"c [PPDSP-FREEZE-PROBE] solver={solver_name} "
                                f"freeze_api={freeze_supported} note={freeze_note}"
                            )
                        model = _call_compute_with_timer(rc2, tracker)
                except _RC2Timeout:
                    tracker.timed_out = True
                    model = None

                if tracker.is_timeout():
                    break
                if model is None:
                    proven_unsat = True
                    break

                violated, new_cuts, xy_model = check_and_generate_cuts(
                    inst=inst,
                    full_model=model,
                    cut_type=cut_type,
                    enable_broadcast=enable_broadcast,
                    identical_vehicles=identical_vehicles,
                )

                if not violated:
                    tracker.record_feasible_model(xy_model)
                    if tracker.best_penalty is not None:
                        tracker.record_lb(tracker.best_penalty, force=False)
                    proven_optimal = True
                    break

                accumulated_cuts.extend(new_cuts)
                tracker.total_cuts += len(new_cuts)
                tracker.total_cut_lits += sum(len(c) for c in new_cuts)

                if (
                    tracker.cegar_iters == 1
                    or tracker.total_cuts % 500 < len(new_cuts)
                ):
                    logger.write(
                        f"c [PPDSP-DEBUG] iter {tracker.cegar_iters}, "
                        f"cuts {tracker.total_cuts}, lits {tracker.total_cut_lits}, "
                        f"lb {tracker.best_lb}"
                    )

        # Finalize: force-emit final LB, status, wall-clock, v-line, and evaluateSolution
        tracker.record_lb(tracker.best_lb, force=True, allow_equal=True)
        wall_sec = tracker.elapsed()

        if proven_optimal and not tracker.timed_out:
            logger.write("s OPTIMUM FOUND")
        elif proven_unsat and not tracker.timed_out:
            logger.write("s UNSATISFIABLE")
        else:
            logger.write("c [UWrMaxSAT] Timeout reached.")
            if tracker.best_xy_model is not None:
                logger.write("s SATISFIABLE")
            else:
                logger.write("s UNKNOWN")

        if tracker.best_xy_model is not None:
            v_lits = sorted(v for v in tracker.best_xy_model if 0 < v <= last_y)
            logger.write("v " + " ".join(map(str, v_lits)))

        logger.write(
            f"c [PPDSP-RC2-STATS] iters={tracker.cegar_iters} cores={tracker.core_count} "
            f"cuts={tracker.total_cuts} cut_lits={tracker.total_cut_lits}"
        )
        logger.write(f"c [PPDSP-WALL] {wall_sec:.3f} s")

        # Flush/close logger before PPDSP_utils appends evaluation block to log_file
        logger.close()

        validated_obj: Optional[int] = None
        profit_ub = total_revenue - tracker.best_lb

        if tracker.best_xy_model is not None:
            PPDSP_utils.printVehRoutes(inst, tracker.best_xy_model, log_file)
            validated_obj = PPDSP_utils.evaluateSolution(inst, tracker.best_xy_model, log_file)
            assert validated_obj == tracker.best_obj, (
                f"Objective mismatch: evaluateSolution={validated_obj} vs internal={tracker.best_obj}"
            )
            assert validated_obj <= profit_ub, (
                f"Bound inversion: validated_obj={validated_obj} > profit_ub={profit_ub}"
            )
            with open(log_file, "a", encoding="utf-8") as f:
                f.write(f"[UWrMaxSAT] OBJ: {validated_obj}\n")
                f.write(f"[UWrMaxSAT] BOUND: {profit_ub}\n")
            print(f"[UWrMaxSAT] OBJ: {validated_obj}", flush=True)
            print(f"[UWrMaxSAT] BOUND: {profit_ub}", flush=True)
        else:
            with open(log_file, "a", encoding="utf-8") as f:
                f.write(f"[UWrMaxSAT] BOUND: {profit_ub}\n")
                f.write("\n[UWrMaxSAT] No feasible solution found.\n")
            print(f"[UWrMaxSAT] BOUND: {profit_ub}", flush=True)
            print("[UWrMaxSAT] No feasible solution found.", flush=True)

        return {
            "instance": pdp_name,
            "reqs": num_reqs,
            "vehs": num_vehs,
            "knn": knn,
            "mode": mode,
            "cut_type": cut_type,
            "solver": solver_name,
            "optimal": bool(proven_optimal and not tracker.timed_out),
            "timeout": bool(tracker.timed_out or not (proven_optimal or proven_unsat)),
            "obj": validated_obj,
            "lb_penalty": tracker.best_lb,
            "profit_ub": profit_ub,
            "wall_sec": wall_sec,
            "time_to_best": tracker.best_time,
            "cegar_iters": tracker.cegar_iters,
            "cuts": tracker.total_cuts,
            "freeze_supported": freeze_supported,
            "log_file": log_file,
        }
    finally:
        logger.close()


def main():
    parser = argparse.ArgumentParser(
        description="PPDSP External CEGAR Baseline using PySAT RC2 / RC2Stratified"
    )
    parser.add_argument("instance", type=str, help="Benchmark name without extension (e.g., P-n19-k2)")
    parser.add_argument("reqs", type=int, help="Number of requests (e.g., 27)")
    parser.add_argument("--vehs", type=int, default=None, help="Fleet size (auto-detected from vehicleInfo CSV if omitted)")
    parser.add_argument("--cap", type=int, default=-1, help="Fallback capacity (CSV data used by default)")
    parser.add_argument("--knn", type=int, default=3, help="k-NN sparsification factor (default: 3)")
    parser.add_argument("--cut_type", type=str, default="order", choices=["path", "order"], help="Capacity cut type")
    parser.add_argument("--mode", type=str, default="incremental", choices=["incremental", "rebuild"], help="CEGAR loop mode")
    parser.add_argument("--solver", type=str, default="g4", help="PySAT SAT backend (default: g4)")
    parser.add_argument("--time", type=float, default=3600.0, help="Wall-clock time limit in seconds (default: 3600)")
    parser.add_argument("--lb_prt_sec", type=float, default=10.0, help="Lower-bound log period in seconds (default: 10)")
    parser.add_argument("--no_strat", action="store_true", help="Use plain unstratified RC2 instead of RC2Stratified")
    parser.add_argument("--no_adapt", action="store_true", help="Disable RC2 AM1 adaptation (adapt=False)")
    parser.add_argument("--no_exhaust", action="store_true", help="Disable RC2 core exhaustion (exhaust=False)")
    parser.add_argument("--no_minz", action="store_true", help="Disable RC2 core minimization (minz=False)")
    parser.add_argument("--no_broadcast", action="store_true", help="Disable homogeneous vehicle cut broadcasting")
    parser.add_argument("--log_file", type=str, default=None, help="Explicit output .out file path")

    args = parser.parse_args()
    pdp_name = args.instance.replace(".vrp", "")
    num_vehs = args.vehs if args.vehs is not None else _auto_detect_num_vehs(pdp_name)
    if num_vehs is None:
        print(f"[Error] Could not auto-detect fleet size for {pdp_name}. Pass --vehs.", file=sys.stderr)
        sys.exit(1)

    run_rc2_cegar(
        pdp_name=pdp_name,
        num_reqs=args.reqs,
        num_vehs=num_vehs,
        capacity=args.cap,
        knn=args.knn,
        cut_type=args.cut_type,
        mode=args.mode,
        solver_name=args.solver,
        time_limit=args.time,
        lb_prt_sec=args.lb_prt_sec,
        use_strat=not args.no_strat,
        adapt=not args.no_adapt,
        exhaust=not args.no_exhaust,
        minz=not args.no_minz,
        enable_broadcast=not args.no_broadcast,
        log_file=args.log_file,
    )


if __name__ == "__main__":
    main()
