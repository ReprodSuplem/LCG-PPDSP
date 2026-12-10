#!/usr/bin/env python3
# ppdsp_swc.py
# Eager Sequential Weighted Counter (SWC) capacity baseline.
#
# Formulation (exact):
#   1) Base WCNF identical to ppdsp_maxsat.py (x, y, nu variables + Eqs. (12)-(21), k-NN/Rec, SBC, EVP).
#   2) For each vehicle t in T, active non-degenerate request r (f(r) != g(r), 0 < q_r <= c_t),
#      and position eps in {0, ..., |V|-3}:
#        a[t,r,eps] <=> (y^t_r /\ nu^t_{f(r),eps} /\ ~nu^t_{g(r),eps})   (4 Tseitin clauses)
#   3) For each (t, eps), scale q_r and c_t by d_t = gcd(c_t, {q_r}), and encode:
#        sum_r (q_r / d_t) * a[t,r,eps] <= c_t / d_t
#      via PySAT PBEnc.leq(..., encoding=EncType.seqcounter).
#      (If q_r > c_t for some non-degenerate r, unit clause [-y^t_r] is added directly.)
#   4) Solve the resulting eager WCNF with UWrMaxSat v1.6.0 (`uwrmaxsat`) WITHOUT any `-ppdsp`
#      options (no CEGAR callbacks). Uses `-bm` so v1.6.0 outputs the full model cleanly without
#      depending on `-ppdsp-lastY`.
#
# Records:
#   - Variable count (base / a-vars / SWC PB vars / total)
#   - Clause count (base hard / base soft / a-clauses / SWC PB clauses / total)
#   - Formula generation wall-clock time (with hard timeout -> marked as "GENERATION FAILED")
#   - Peak memory (RSS in MB for Python generation + child solver via resource.getrusage)
#
# Output log format is 100% compatible with ppdsp_results.py.

import argparse
import functools
import glob
import math
import os
import re
import resource
import signal
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

from pysat.pb import EncType, PBEnc

from ppdsp_maxsat import PPDSP_MaxSAT
from ppdsp_utils import PPDSP_utils
from ppdsp_cegar_py import compute_model_penalty, compute_total_revenue


class GenerationTimeoutError(Exception):
    """Raised when eager SWC formula generation exceeds gen_time_limit."""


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


def _get_peak_rss_mb(who: int = resource.RUSAGE_SELF) -> float:
    """Return peak resident set size in MiB (Linux reports ru_maxrss in KiB; macOS in bytes)."""
    val = resource.getrusage(who).ru_maxrss
    if sys.platform == "darwin":
        return val / (1024.0 * 1024.0)
    return val / 1024.0


def _build_base_ppdsp_wcnf_in_memory(
    pdp_name: str,
    num_reqs: int,
    num_vehs: int,
    capacity: int,
    knn: int,
) -> PPDSP_MaxSAT:
    """Construct the exact base WCNF from ppdsp_maxsat.py in memory."""
    inst = PPDSP_MaxSAT(
        pdpName=pdp_name,
        num_reqs=num_reqs,
        num_vehs=num_vehs,
        capacity=capacity,
        knn=knn,
        cut_type="swc",
    )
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


def build_eager_swc_wcnf(
    pdp_name: str,
    num_reqs: int,
    num_vehs: int,
    capacity: int = -1,
    knn: int = 3,
    gen_time_limit: float = 600.0,
) -> Tuple[PPDSP_MaxSAT, Dict[str, object]]:
    """
    Build the exact eager SWC WCNF formula with a strict wall-clock generation
    timeout (`gen_time_limit` seconds).

    Raises GenerationTimeoutError if generation exceeds `gen_time_limit`.
    Returns (inst, stats_dict).
    """
    t0 = time.monotonic()

    def _check_gen_timeout(stage: str) -> None:
        if gen_time_limit > 0 and (time.monotonic() - t0) >= gen_time_limit:
            raise GenerationTimeoutError(
                f"Formula generation timed out after {time.monotonic() - t0:.2f}s "
                f"(limit={gen_time_limit}s) during {stage}"
            )

    # Install SIGALRM safeguard when running in main thread on POSIX so even a single
    # slow PBEnc.leq() call cannot overshoot gen_time_limit indefinitely.
    use_alarm = (
        hasattr(signal, "SIGALRM")
        and hasattr(signal, "setitimer")
        and gen_time_limit > 0
        and threading.current_thread() is threading.main_thread()
    )
    prev_handler = None

    def _alarm_handler(_signum, _frame):
        raise GenerationTimeoutError(
            f"Formula generation timed out via SIGALRM after {time.monotonic() - t0:.2f}s "
            f"(limit={gen_time_limit}s)"
        )

    if use_alarm:
        prev_handler = signal.signal(signal.SIGALRM, _alarm_handler)
        signal.setitimer(signal.ITIMER_REAL, float(gen_time_limit))

    try:
        inst = _build_base_ppdsp_wcnf_in_memory(
            pdp_name=pdp_name,
            num_reqs=num_reqs,
            num_vehs=num_vehs,
            capacity=capacity,
            knn=knn,
        )
        _check_gen_timeout("base WCNF construction")

        base_vars = max(int(inst.wcnf.nv), int(inst.getLastNuVarID()), int(inst.varID))
        base_hard = len(inst.wcnf.hard)
        base_soft = len(inst.wcnf.soft)
        top_id = base_vars

        num_bits = inst.lenOfLocation - 1  # eps in {0, ..., |V|-3}
        a_var_count = 0
        a_clause_count = 0
        pb_var_count = 0
        pb_clause_count = 0
        pb_calls = 0
        unit_forbid_count = 0
        gcd_per_veh: List[int] = []
        scaled_cap_per_veh: List[int] = []

        for t in range(inst.lenOfVehicle):
            _check_gen_timeout(f"vehicle {t} setup")
            cap = int(inst.vehicleList[t][0])

            # Filter non-degenerate positive-demand requests for vehicle t
            valid_reqs: List[int] = []
            valid_demands: List[int] = []
            for r in range(inst.lenOfRequest):
                q_r = int(inst.requestList[r][1])
                pk = int(inst.requestList[r][2])
                dp = int(inst.requestList[r][3])
                if pk == dp or q_r <= 0:
                    continue
                if q_r > cap:
                    # Single request exceeds vehicle capacity -> cannot be served by vehicle t
                    inst.wcnf.hard.append([-inst.yVarList[r][t]])
                    unit_forbid_count += 1
                    continue
                valid_reqs.append(r)
                valid_demands.append(q_r)

            if not valid_reqs or sum(valid_demands) <= cap:
                # Capacity constraint is trivially satisfied for vehicle t at all positions
                gcd_per_veh.append(1)
                scaled_cap_per_veh.append(cap)
                continue

            # Scale demands and capacity by their GCD to shrink the SWC encoding
            g = functools.reduce(math.gcd, valid_demands, cap)
            if g <= 0:
                g = 1
            cap_scaled = cap // g
            weights_scaled = [q // g for q in valid_demands]
            gcd_per_veh.append(g)
            scaled_cap_per_veh.append(cap_scaled)

            req_triples = [
                (inst.yVarList[r][t], int(inst.requestList[r][2]), int(inst.requestList[r][3]))
                for r in valid_reqs
            ]

            for eps in range(num_bits):
                _check_gen_timeout(f"vehicle {t}, eps {eps}/{num_bits}")
                a_lits: List[int] = []
                new_a_clauses: List[List[int]] = []

                for y_var, pk, dp in req_triples:
                    top_id += 1
                    a_var = top_id
                    nu_pk = inst.nuVarList[t][pk][eps]
                    nu_dp = inst.nuVarList[t][dp][eps]
                    # a_var <=> (y_var /\ nu_pk /\ ~nu_dp)
                    new_a_clauses.append([-a_var, y_var])
                    new_a_clauses.append([-a_var, nu_pk])
                    new_a_clauses.append([-a_var, -nu_dp])
                    new_a_clauses.append([a_var, -y_var, -nu_pk, nu_dp])
                    a_lits.append(a_var)

                inst.wcnf.hard.extend(new_a_clauses)
                a_var_count += len(a_lits)
                a_clause_count += len(new_a_clauses)

                _check_gen_timeout(f"PBEnc.leq vehicle {t}, eps {eps}/{num_bits}")
                prev_top = top_id
                cnf_pb = PBEnc.leq(
                    lits=a_lits,
                    weights=weights_scaled,
                    bound=cap_scaled,
                    top_id=top_id,
                    encoding=EncType.seqcounter,
                )
                if cnf_pb.nv > top_id:
                    pb_var_count += (cnf_pb.nv - prev_top)
                    top_id = cnf_pb.nv
                inst.wcnf.hard.extend(cnf_pb.clauses)
                pb_clause_count += len(cnf_pb.clauses)
                pb_calls += 1

        inst.wcnf.nv = max(int(inst.wcnf.nv), top_id)
        gen_time = time.monotonic() - t0
        peak_rss_mb = _get_peak_rss_mb(resource.RUSAGE_SELF)

        stats = {
            "base_vars": base_vars,
            "base_hard": base_hard,
            "base_soft": base_soft,
            "a_vars": a_var_count,
            "a_clauses": a_clause_count,
            "pb_vars": pb_var_count,
            "pb_clauses": pb_clause_count,
            "pb_calls": pb_calls,
            "unit_forbid": unit_forbid_count,
            "total_vars": inst.wcnf.nv,
            "total_hard": len(inst.wcnf.hard),
            "total_soft": len(inst.wcnf.soft),
            "total_clauses": len(inst.wcnf.hard) + len(inst.wcnf.soft),
            "gcd_per_veh": gcd_per_veh,
            "scaled_cap_per_veh": scaled_cap_per_veh,
            "gen_time_sec": gen_time,
            "gen_peak_rss_mb": peak_rss_mb,
        }
        return inst, stats
    finally:
        if use_alarm:
            signal.setitimer(signal.ITIMER_REAL, 0.0)
            signal.signal(signal.SIGALRM, prev_handler)


def _write_wcnf_with_timeout(wcnf, filepath: str, start_time: float, gen_time_limit: float) -> None:
    """
    Write WCNF in standard old WCNF format (`p wcnf nv nc top`), identical to
    PySAT WCNF.to_file() and directly accepted by UWrMaxSat v1.6.0, while checking
    gen_time_limit periodically so huge disk writes cannot hang indefinitely.
    """
    topw = sum(int(w) for w in wcnf.wght) + 1
    if hasattr(wcnf, "topw") and wcnf.topw is not None and int(wcnf.topw) > topw:
        topw = int(wcnf.topw)
    nv = int(wcnf.nv)
    nc = len(wcnf.hard) + len(wcnf.soft)

    with open(filepath, "w", encoding="utf-8", buffering=1024 * 1024) as f:
        f.write(f"p wcnf {nv} {nc} {topw}\n")
        top_prefix = f"{topw} "
        for idx, cl in enumerate(wcnf.hard):
            if (idx & 65535) == 0 and gen_time_limit > 0:
                if (time.monotonic() - start_time) >= gen_time_limit:
                    raise GenerationTimeoutError(
                        f"WCNF export timed out after {time.monotonic() - start_time:.2f}s "
                        f"(limit={gen_time_limit}s)"
                    )
            f.write(top_prefix + " ".join(map(str, cl)) + " 0\n")
        for idx, (cl, w) in enumerate(zip(wcnf.soft, wcnf.wght)):
            if (idx & 65535) == 0 and gen_time_limit > 0:
                if (time.monotonic() - start_time) >= gen_time_limit:
                    raise GenerationTimeoutError(
                        f"WCNF export timed out after {time.monotonic() - start_time:.2f}s "
                        f"(limit={gen_time_limit}s)"
                    )
            f.write(f"{int(w)} " + " ".join(map(str, cl)) + " 0\n")


def parse_v_line_to_positive_xy(v_line_body: str, last_y: int) -> List[int]:
    """
    Parse either UWrMaxSat binary `-bm` model (`010110...`) or space-separated
    integer DIMACS model (`1 -2 3 ...`) and return sorted positive literals <= last_y.
    """
    body = v_line_body.strip()
    if not body:
        return []
    tokens = body.split()
    # Binary model format (-bm): single token composed solely of '0' and '1'
    if len(tokens) == 1 and len(tokens[0]) > 1 and set(tokens[0]).issubset({"0", "1"}):
        bits = tokens[0]
        limit = min(len(bits), last_y)
        return [i + 1 for i in range(limit) if bits[i] == "1"]
    # Standard integer literal list format
    pos: List[int] = []
    for tok in tokens:
        if tok == "0":
            continue
        try:
            lit = int(tok)
        except ValueError:
            continue
        if 0 < lit <= last_y:
            pos.append(lit)
    return sorted(set(pos))


def run_eager_swc(
    pdp_name: str,
    num_reqs: int,
    num_vehs: int,
    capacity: int = -1,
    knn: int = 3,
    time_limit: float = 3600.0,
    gen_time_limit: float = 600.0,
    solver_bin: str = "uwrmaxsat",
    keep_wcnf: bool = False,
    log_file: Optional[str] = None,
    wcnf_file: Optional[str] = None,
) -> dict:
    """
    Generate eager SWC WCNF (with generation timeout) and solve using UWrMaxSat v1.6.0
    WITHOUT any `-ppdsp` options.
    """
    base_name = f"ppdsp_{pdp_name}_r{num_reqs}v{num_vehs}k{knn}_swc"
    if log_file is None:
        log_file = base_name + ".out"
    if wcnf_file is None:
        wcnf_file = base_name + ".wcnf"

    log_fp = open(log_file, "w", encoding="utf-8")

    def log(msg: str) -> None:
        print(msg, flush=True)
        log_fp.write(msg + "\n")
        log_fp.flush()

    t_all0 = time.monotonic()
    try:
        log(
            f"c [PPDSP-SWC] instance={pdp_name} reqs={num_reqs} vehs={num_vehs} "
            f"knn={knn} time_limit={time_limit}s gen_time_limit={gen_time_limit}s "
            f"solver_bin={solver_bin}"
        )

        # ---- Phase 1: Eager SWC Formula Generation ----
        try:
            inst, gen_stats = build_eager_swc_wcnf(
                pdp_name=pdp_name,
                num_reqs=num_reqs,
                num_vehs=num_vehs,
                capacity=capacity,
                knn=knn,
                gen_time_limit=gen_time_limit,
            )
            _write_wcnf_with_timeout(inst.wcnf, wcnf_file, t_all0, gen_time_limit)
        except (GenerationTimeoutError, MemoryError) as exc:
            gen_elapsed = time.monotonic() - t_all0
            peak_rss = _get_peak_rss_mb(resource.RUSAGE_SELF)
            reason = "MEMORY_LIMIT" if isinstance(exc, MemoryError) else "GEN_TIMEOUT"
            log(f"c [PPDSP-SWC-GEN-FAILED] status=GENERATION_FAILED reason={reason} detail={exc}")
            log(f"c [PPDSP-SWC-STATS] gen_failed=1 gen_time={gen_elapsed:.3f}s peak_rss_mb={peak_rss:.2f}")
            log("c [UWrMaxSAT] Timeout reached.")
            log("s UNKNOWN")
            log(f"c [PPDSP-WALL] {gen_elapsed:.3f} s")
            log("[UWrMaxSAT] No feasible solution found.")
            if os.path.exists(wcnf_file) and not keep_wcnf:
                try:
                    os.remove(wcnf_file)
                except OSError:
                    pass
            return {
                "instance": pdp_name,
                "reqs": num_reqs,
                "vehs": num_vehs,
                "knn": knn,
                "gen_failed": True,
                "gen_fail_reason": reason,
                "gen_time_sec": gen_elapsed,
                "peak_rss_mb": peak_rss,
                "optimal": False,
                "timeout": True,
                "obj": None,
                "lb_penalty": None,
                "profit_ub": None,
                "wall_sec": gen_elapsed,
                "log_file": log_file,
            }

        gen_total_sec = time.monotonic() - t_all0
        gen_peak_rss = _get_peak_rss_mb(resource.RUSAGE_SELF)
        wcnf_size_mb = os.path.getsize(wcnf_file) / (1024.0 * 1024.0)
        total_revenue = compute_total_revenue(inst)
        last_y = inst.getLastYVarID()

        log(
            f"c [PPDSP-SWC-STATS] gen_failed=0 "
            f"base_vars={gen_stats['base_vars']} a_vars={gen_stats['a_vars']} "
            f"pb_vars={gen_stats['pb_vars']} total_vars={gen_stats['total_vars']} "
            f"base_hard={gen_stats['base_hard']} a_clauses={gen_stats['a_clauses']} "
            f"pb_clauses={gen_stats['pb_clauses']} total_hard={gen_stats['total_hard']} "
            f"total_soft={gen_stats['total_soft']} total_clauses={gen_stats['total_clauses']} "
            f"pb_calls={gen_stats['pb_calls']} gcd={gen_stats['gcd_per_veh']} "
            f"scaled_cap={gen_stats['scaled_cap_per_veh']} "
            f"gen_time={gen_total_sec:.3f}s wcnf_mb={wcnf_size_mb:.2f} "
            f"gen_peak_rss_mb={gen_peak_rss:.2f} W_rev={total_revenue}"
        )

        # ---- Phase 2: Solve with UWrMaxSat v1.6.0 (NO -ppdsp* options!) ----
        # `-bm` outputs compact binary model on OPTIMUM FOUND, avoiding the v1.6.0
        # `opt_ppdsp_lastY == -1` empty-v-line pitfall when `-ppdsp-lastY` is omitted.
        cmd = [
            "stdbuf", "-oL",
            solver_bin,
            "-no-bin", "-no-sat", "-no-par", "-no-scip", "-bm",
            wcnf_file,
        ]
        log("c [PPDSP-SWC-CMD] " + " ".join(cmd))

        solve_start = time.monotonic()
        timed_out = False
        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            errors="replace",
        )

        def _timeout_watcher():
            nonlocal timed_out
            timed_out = True
            if proc.poll() is None:
                try:
                    # SIGINT triggers MsSolver::SIGINT_interrupt -> sets asynch_interrupt
                    # so v1.6.0 flushes best_model (v line) and final LB cleanly.
                    proc.send_signal(signal.SIGINT)
                except Exception:
                    pass
                # Grace window for clean shutdown before SIGTERM / SIGKILL
                for _ in range(100):
                    if proc.poll() is not None:
                        return
                    time.sleep(0.1)
                if proc.poll() is None:
                    try:
                        proc.terminate()
                    except Exception:
                        pass
                    time.sleep(2.0)
                    if proc.poll() is None:
                        try:
                            proc.kill()
                        except Exception:
                            pass

        watcher = threading.Timer(float(time_limit), _timeout_watcher) if time_limit > 0 else None
        if watcher is not None:
            watcher.daemon = True
            watcher.start()

        found_opt = False
        found_unsat = False
        best_xy_model: Optional[List[int]] = None
        best_lb: Optional[int] = None
        best_penalty_reported: Optional[int] = None
        last_line_was_elapsed = False
        re_found_sol = re.compile(r"^c\s+(?:Found|Next)\s+solution:\s*(\d+)")
        re_o_line = re.compile(r"^o\s+(\d+)")
        re_ppdsp_lb = re.compile(r"^c\s+\[PPDSP-LB\]\s+([\d\.]+)\s+(\d+)")
        re_c_lb = re.compile(r"^c\s+LB\s+(\d+)")

        try:
            assert proc.stdout is not None
            for raw_line in proc.stdout:
                line = raw_line.rstrip("\r\n")
                t_now = time.monotonic() - solve_start

                if "[UWrMaxSAT Error]" in line:
                    log(line)
                    raise RuntimeError(f"UWrMaxSat aborted with error: {line}")

                # Intercept v-line: parse and keep only filtered positive x/y <= last_y
                if line.startswith("v ") or line == "v":
                    parsed_xy = parse_v_line_to_positive_xy(line[1:], last_y)
                    if parsed_xy or best_xy_model is None:
                        best_xy_model = parsed_xy
                    log("v " + " ".join(map(str, parsed_xy)))
                    last_line_was_elapsed = False
                    continue

                # Normalize C++ `c [Elapsed time] 0.00 s` (when PPDSP_startTimer wasn't called)
                if line.startswith("c [Elapsed time]"):
                    log(f"c [Elapsed time] {t_now:.2f} s")
                    last_line_was_elapsed = True
                    continue

                m_sol = re_found_sol.match(line)
                if m_sol:
                    pen = int(m_sol.group(1))
                    if not last_line_was_elapsed:
                        log(f"c [Elapsed time] {t_now:.2f} s")
                    log(line)
                    best_penalty_reported = pen
                    last_line_was_elapsed = False
                    continue

                m_o = re_o_line.match(line)
                if m_o:
                    best_penalty_reported = int(m_o.group(1))
                    log(line)
                    last_line_was_elapsed = False
                    continue

                m_lb = re_ppdsp_lb.match(line)
                if m_lb:
                    lb_val = int(m_lb.group(2))
                    if best_lb is None or lb_val > best_lb:
                        best_lb = lb_val
                    # Replace unstarted 0.00 timestamp with true wall-clock elapsed time
                    c_t = float(m_lb.group(1))
                    use_t = t_now if (c_t == 0.0 and t_now > 0.05) else c_t
                    log(f"c [PPDSP-LB] {use_t:.2f} {lb_val}")
                    last_line_was_elapsed = False
                    continue

                m_clb = re_c_lb.match(line)
                if m_clb:
                    lb_val = int(m_clb.group(1))
                    if best_lb is None or lb_val > best_lb:
                        best_lb = lb_val
                    log(line)
                    log(f"c [PPDSP-LB] {t_now:.2f} {lb_val}")
                    last_line_was_elapsed = False
                    continue

                if line.strip() == "s OPTIMUM FOUND":
                    if not timed_out:
                        found_opt = True
                        log(line)
                    else:
                        # Guard against late race condition after timeout
                        log("c [PPDSP-SWC] Suppressed OPTIMUM FOUND after timeout")
                    last_line_was_elapsed = False
                    continue

                if line.strip() == "s UNSATISFIABLE":
                    found_unsat = True
                    log(line)
                    last_line_was_elapsed = False
                    continue

                # Suppress raw c [PPDSP-WALL] from C++ (would be 0.000 without -ppdsp)
                if line.startswith("c [PPDSP-WALL]"):
                    last_line_was_elapsed = False
                    continue

                log(line)
                last_line_was_elapsed = False

            proc.wait()
        finally:
            if watcher is not None:
                watcher.cancel()

        solve_wall = time.monotonic() - solve_start
        child_peak_rss = _get_peak_rss_mb(resource.RUSAGE_CHILDREN)
        self_peak_rss = _get_peak_rss_mb(resource.RUSAGE_SELF)
        overall_peak_rss = max(self_peak_rss, child_peak_rss)

        if found_opt and best_penalty_reported is not None:
            if best_lb is None or best_penalty_reported > best_lb:
                best_lb = best_penalty_reported

        if best_lb is not None:
            log(f"c [PPDSP-LB] {solve_wall:.2f} {best_lb}")

        if timed_out or not (found_opt or found_unsat):
            log("c [UWrMaxSAT] Timeout reached.")

        log(
            f"c [PPDSP-SWC-MEM] gen_peak_rss_mb={gen_peak_rss:.2f} "
            f"solver_peak_rss_mb={child_peak_rss:.2f} overall_peak_rss_mb={overall_peak_rss:.2f}"
        )
        log(f"c [PPDSP-WALL] {solve_wall:.3f} s")

        log_fp.close()
        log_fp = None

        validated_obj: Optional[int] = None
        profit_ub: Optional[int] = (total_revenue - best_lb) if best_lb is not None else None

        if best_xy_model is not None:
            # Even empty model (all requests rejected, zero cost -> OBJ = 0) is valid
            filtered_model = PPDSP_utils.extractXYModel(inst, best_xy_model)
            PPDSP_utils.printVehRoutes(inst, filtered_model, log_file)
            validated_obj = PPDSP_utils.evaluateSolution(inst, filtered_model, log_file)
            if profit_ub is not None:
                assert validated_obj <= profit_ub, (
                    f"Bound inversion: validated_obj={validated_obj} > profit_ub={profit_ub}"
                )
            with open(log_file, "a", encoding="utf-8") as f:
                f.write(f"[UWrMaxSAT] OBJ: {validated_obj}\n")
                if profit_ub is not None:
                    f.write(f"[UWrMaxSAT] BOUND: {profit_ub}\n")
            print(f"[UWrMaxSAT] OBJ: {validated_obj}", flush=True)
            if profit_ub is not None:
                print(f"[UWrMaxSAT] BOUND: {profit_ub}", flush=True)
        else:
            with open(log_file, "a", encoding="utf-8") as f:
                if profit_ub is not None:
                    f.write(f"[UWrMaxSAT] BOUND: {profit_ub}\n")
                f.write("\n[UWrMaxSAT] No feasible solution found.\n")
            if profit_ub is not None:
                print(f"[UWrMaxSAT] BOUND: {profit_ub}", flush=True)
            print("[UWrMaxSAT] No feasible solution found.", flush=True)

        if os.path.exists(wcnf_file) and not keep_wcnf:
            try:
                os.remove(wcnf_file)
            except OSError:
                pass

        return {
            "instance": pdp_name,
            "reqs": num_reqs,
            "vehs": num_vehs,
            "knn": knn,
            "gen_failed": False,
            "gen_time_sec": gen_total_sec,
            "total_vars": gen_stats["total_vars"],
            "total_clauses": gen_stats["total_clauses"],
            "a_vars": gen_stats["a_vars"],
            "pb_vars": gen_stats["pb_vars"],
            "pb_clauses": gen_stats["pb_clauses"],
            "peak_rss_mb": overall_peak_rss,
            "optimal": bool(found_opt and not timed_out),
            "timeout": bool(timed_out or not (found_opt or found_unsat)),
            "obj": validated_obj,
            "lb_penalty": best_lb,
            "profit_ub": profit_ub,
            "wall_sec": solve_wall,
            "log_file": log_file,
        }
    finally:
        if log_fp is not None:
            log_fp.close()


def main():
    parser = argparse.ArgumentParser(
        description="PPDSP Eager SWC Capacity Baseline using PySAT PBEnc.leq(seqcounter) + UWrMaxSat v1.6.0"
    )
    parser.add_argument("instance", type=str, help="Benchmark name without extension (e.g., P-n19-k2)")
    parser.add_argument("reqs", type=int, help="Number of requests (e.g., 27)")
    parser.add_argument("--vehs", type=int, default=None, help="Fleet size (auto-detected from vehicleInfo CSV if omitted)")
    parser.add_argument("--cap", type=int, default=-1, help="Fallback capacity (CSV data used by default)")
    parser.add_argument("--knn", type=int, default=3, help="k-NN sparsification factor (default: 3)")
    parser.add_argument("--time", type=float, default=3600.0, help="Solver wall-clock time limit in seconds (default: 3600)")
    parser.add_argument("--gen_time", type=float, default=600.0, help="Formula generation time limit in seconds (default: 600)")
    parser.add_argument("--solver_bin", type=str, default=os.environ.get("PPDSP_UWR_BIN", "uwrmaxsat"), help="UWrMaxSat v1.6.0 binary path")
    parser.add_argument("--keep_wcnf", action="store_true", help="Keep generated .wcnf file on disk after solving")
    parser.add_argument("--log_file", type=str, default=None, help="Explicit output .out file path")
    parser.add_argument("--wcnf_file", type=str, default=None, help="Explicit temporary .wcnf file path")

    args = parser.parse_args()
    pdp_name = args.instance.replace(".vrp", "")
    num_vehs = args.vehs if args.vehs is not None else _auto_detect_num_vehs(pdp_name)
    if num_vehs is None:
        print(f"[Error] Could not auto-detect fleet size for {pdp_name}. Pass --vehs.", file=sys.stderr)
        sys.exit(1)

    run_eager_swc(
        pdp_name=pdp_name,
        num_reqs=args.reqs,
        num_vehs=num_vehs,
        capacity=args.cap,
        knn=args.knn,
        time_limit=args.time,
        gen_time_limit=args.gen_time,
        solver_bin=args.solver_bin,
        keep_wcnf=args.keep_wcnf,
        log_file=args.log_file,
        wcnf_file=args.wcnf_file,
    )


if __name__ == "__main__":
    main()
