#!/usr/bin/env python3
"""
analyze_production.py
Single-process read-only production log analyzer for PPDSP.

NEVER launches any solver. Supports two modes:
  1) `--inventory` (RUN THIS FIRST on WSL):
     Scans `--maxsat_dir` and `--mip_dir` (and optional `--extra_dirs`), reports file
     types, method counts, filename pattern coverage, `.meta` pairing, presence of
     route lines / `v` lines / `[PPDSP-LB]` / `[Incumbent]` markers, and prints one
     representative sample of key lines per (source, method) for format verification.
  2) Full analysis mode (default, without `--inventory`):
     (a) Independently verifies all production solutions via `independent_verifier.py`
         -> `verify_production.csv` (and breaks down unverifiable runs by method/reason).
     (b) Computes per-run fleet statistics (active vehicles, requests per vehicle,
         per-vehicle peak load ratio, utilization vs. profit correlations)
         -> `fleet_stats.csv`.
     (c) Extracts primal & dual bound trajectories for MaxSAT, Gurobi MIP, and CP-SAT
         -> `trajectories.csv`, and Time-to-Target (90%, 95%, 99% of best profit across
         methods on each (instance, k)) -> `time_to_target.csv`.
     (d) Writes a concise Markdown summary -> `report.md`.
"""

import argparse
import csv
import math
import os
import re
import statistics
import sys
import time
from collections import Counter, defaultdict
from typing import Dict, List, Optional, Sequence, Tuple

# Locate independent_verifier.py in same directory or sibling g2c06_code/
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
for _cand in (_THIS_DIR, os.path.join(_THIS_DIR, "..", "g2c06_code"), os.path.join(_THIS_DIR, "g2c06_code")):
    if os.path.exists(os.path.join(_cand, "independent_verifier.py")) and _cand not in sys.path:
        sys.path.insert(0, _cand)
        break

import independent_verifier as iv

CANONICAL_METHODS = [
    "static", "hybrid_path", "hybrid_node", "full_path", "full_node",
    "cpsat", "maxsat_path", "maxsat_order",
]

# Match canonical `ppdsp_<inst>_r<R>v<V>k<K>_<method>.(out|meta|sol.json)`
RE_CANON = re.compile(
    r"^ppdsp_(.*)_r(\d+)v(\d+)k(\d+)_(.*?)(?:\.sol\.json|\.out|\.meta)$"
)
# Also recognize legacy `ppdsp_<inst>_r<R>v<V>k<K>_maxsat.wcnf_(order|path).out`
RE_LEGACY_WCNF = re.compile(
    r"^ppdsp_(.*)_r(\d+)v(\d+)k(\d+)_maxsat\.wcnf_(order|path)\.out$"
)

RE_KEY_SAMPLE_LINE = re.compile(
    r"(^v\s|^s\s|^o\s|\[PPDSP-LB\]|\[PPDSP-WALL\]|\[Elapsed time\]|"
    r"(Found|Next) solution:|\[UWrMaxSAT\]|\[Gurobi|\[CP-SAT\]|"
    r"\[Incumbent|^Vehicle\s+\d+:|Objective Value|Total Collected Profit|"
    r"Timeout reached|Time limit reached|NO feasible|No feasible)"
)


def parse_filename(filepath: str) -> Optional[Tuple[str, int, int, int, str, str]]:
    """
    Parse filename -> (instance, reqs, vehs, k, method, ext_kind) or None.
    ext_kind in {'out', 'meta', 'sol.json', 'legacy_wcnf_out'}.
    """
    base = os.path.basename(filepath)
    m_leg = RE_LEGACY_WCNF.match(base)
    if m_leg:
        return (
            m_leg.group(1),
            int(m_leg.group(2)),
            int(m_leg.group(3)),
            int(m_leg.group(4)),
            f"maxsat_{m_leg.group(5)}",
            "legacy_wcnf_out",
        )
    m = RE_CANON.match(base)
    if not m:
        return None
    if base.endswith(".sol.json"):
        ext_kind = "sol.json"
    elif base.endswith(".meta"):
        ext_kind = "meta"
    else:
        ext_kind = "out"
    method = m.group(5)
    # Normalize method aliases if any
    if method == "static_path" or method == "static_node":
        method = "static"
    return (
        m.group(1),
        int(m.group(2)),
        int(m.group(3)),
        int(m.group(4)),
        method,
        ext_kind,
    )


def scan_directory_tree(root_dir: str, recursive: bool = False) -> List[str]:
    if not root_dir or not os.path.isdir(root_dir):
        return []
    files: List[str] = []
    if recursive:
        for r, _, fns in os.walk(root_dir):
            for fn in sorted(fns):
                files.append(os.path.join(r, fn))
    else:
        for fn in sorted(os.listdir(root_dir)):
            fp = os.path.join(root_dir, fn)
            if os.path.isfile(fp):
                files.append(fp)
    return files


def _classify_extension(filename: str) -> str:
    if filename.endswith(".sol.json"):
        return ".sol.json"
    if ".wcnf_" in filename and filename.endswith(".out"):
        return ".wcnf_*.out"
    _, ext = os.path.splitext(filename)
    return ext if ext else "(no_ext)"


def _probe_log_markers(filepath: str) -> Dict[str, int]:
    """Quick single-pass marker count on a text log file."""
    counts = {
        "v_line": 0,
        "ppdsp_lb": 0,
        "elapsed_found": 0,
        "gurobi_incumbent": 0,
        "cpsat_incumbent": 0,
        "vehicle_route": 0,
        "raw_xy": 0,
        "eval_block": 0,
        "opt_found": 0,
        "timeout": 0,
    }
    try:
        txt = open(filepath, "r", encoding="utf-8", errors="replace").read()
    except OSError:
        return counts

    counts["v_line"] = len(re.findall(r"^v(?:\s|$)", txt, re.M))
    counts["ppdsp_lb"] = len(re.findall(r"c \[PPDSP-LB\]\s+[\d\.]+\s+\d+", txt))
    counts["elapsed_found"] = len(
        re.findall(r"c (?:Found|Next) solution:\s*\d+", txt)
    )
    counts["gurobi_incumbent"] = len(
        re.findall(r"\[Incumbent\]\s*Time:\s*[\d\.]+s\s*\|\s*Obj:", txt)
    )
    counts["cpsat_incumbent"] = len(
        re.findall(r"\[Incumbent\s+\d+\]\s*Time:\s*[\d\.]+s\s*\|\s*Obj:", txt)
    )
    counts["vehicle_route"] = len(re.findall(r"^Vehicle\s+\d+:", txt, re.M))
    counts["raw_xy"] = 1 if "===== RAW XY MODEL =====" in txt else 0
    counts["eval_block"] = 1 if "PPDSP SOLUTION EVALUATION" in txt else 0
    counts["opt_found"] = 1 if (
        re.search(r"OPTIMUM FOUND|\[CP-SAT\] Status:\s*OPTIMAL|\[Gurobi.*?\] Status:\s*2\b", txt)
    ) else 0
    counts["timeout"] = 1 if (
        re.search(r"Timeout reached|Time limit reached|\[Gurobi.*?\] Status:\s*9\b", txt, re.I)
    ) else 0
    return counts


def _extract_sample_lines(filepath: str, max_lines: int = 25) -> List[str]:
    """Return representative key lines (head + middle + tail) from a log file."""
    matched: List[str] = []
    try:
        with open(filepath, "r", encoding="utf-8", errors="replace") as f:
            for ln in f:
                s = ln.rstrip("\r\n")
                if RE_KEY_SAMPLE_LINE.search(s):
                    if len(s) > 140:
                        s = s[:137] + "..."
                    matched.append(s)
    except OSError as exc:
        return [f"<unreadable: {exc}>"]

    if len(matched) <= max_lines:
        return matched
    head_n = max_lines // 2
    tail_n = max_lines - head_n - 1
    return matched[:head_n] + [f"... ({len(matched) - head_n - tail_n} key lines omitted) ..."] + matched[-tail_n:]


# ===========================================================================
# Mode 1: --inventory
# ===========================================================================
def run_inventory(args) -> int:
    sources: List[Tuple[str, str]] = []
    if args.maxsat_dir:
        sources.append(("maxsat_dir", args.maxsat_dir))
    if args.mip_dir:
        sources.append(("mip_dir", args.mip_dir))
    if args.meta_dir and args.meta_dir not in (args.maxsat_dir, args.mip_dir):
        sources.append(("meta_dir", args.meta_dir))
    for idx, d in enumerate(args.extra_dirs or [], 1):
        sources.append((f"extra_dir_{idx}", d))

    lines: List[str] = []
    lines.append("# Production Log Inventory Report (`--inventory`)\n")

    # Build global index of .meta and .sol.json across all provided dirs
    meta_index: Dict[str, str] = {}
    json_index: Dict[str, str] = {}
    for _, d in sources:
        for fp in scan_directory_tree(d, recursive=args.recursive):
            b = os.path.basename(fp)
            if b.endswith(".meta"):
                meta_index[b] = fp
            elif b.endswith(".sol.json"):
                json_index[b] = fp

    for src_name, d in sources:
        lines.append(f"## Source `{src_name}`: `{d}`\n")
        if not os.path.isdir(d):
            lines.append(f"- **[MISSING DIRECTORY]** `{d}` does not exist.\n")
            continue

        all_files = scan_directory_tree(d, recursive=args.recursive)
        ext_counts = Counter(_classify_extension(os.path.basename(fp)) for fp in all_files)
        lines.append(f"- Total files scanned: **{len(all_files)}**")
        lines.append("- File extensions: " + ", ".join(f"`{k}`={v}" for k, v in sorted(ext_counts.items())))

        by_method: Dict[str, List[str]] = defaultdict(list)
        unmatched_out: List[str] = []
        for fp in all_files:
            parsed = parse_filename(fp)
            if parsed is None:
                if fp.endswith((".out", ".log")):
                    unmatched_out.append(os.path.basename(fp))
                continue
            _, _, _, _, method, ext_kind = parsed
            if ext_kind in ("out", "legacy_wcnf_out"):
                by_method[f"{method} ({ext_kind})"].append(fp)

        if unmatched_out:
            lines.append(
                f"- Unmatched `.out`/`.log` files: **{len(unmatched_out)}** "
                f"(examples: {', '.join(f'`{x}`' for x in unmatched_out[:5])})"
            )

        if not by_method:
            lines.append("- No canonical `ppdsp_*.out` solver logs found in this directory.\n")
            continue

        lines.append(
            "\n| Method (format) | Logs | Has `.meta` | Has `.sol.json` | Has `v` | Has `Vehicle:` | Has `[PPDSP-LB]` | Has `[Incumbent]` | Has `Found sol:` |"
        )
        lines.append("| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")

        samples_to_print: List[Tuple[str, str]] = []
        for m_key in sorted(by_method.keys()):
            fps = by_method[m_key]
            n_meta = n_json = n_v = n_veh = n_lb = n_inc = n_fnd = 0
            sample_fp = fps[0]
            best_sample_score = -1
            for fp in fps:
                base = os.path.basename(fp)
                stem = base[:-4] if base.endswith(".out") else base
                if (stem + ".meta") in meta_index:
                    n_meta += 1
                if (stem + ".sol.json") in json_index:
                    n_json += 1
                mk = _probe_log_markers(fp)
                if mk["v_line"] > 0:
                    n_v += 1
                if mk["vehicle_route"] > 0:
                    n_veh += 1
                if mk["ppdsp_lb"] > 0:
                    n_lb += 1
                if mk["gurobi_incumbent"] > 0 or mk["cpsat_incumbent"] > 0:
                    n_inc += 1
                if mk["elapsed_found"] > 0:
                    n_fnd += 1
                score = (1 if mk["eval_block"] else 0) + (1 if mk["ppdsp_lb"] else 0) + (1 if (mk["gurobi_incumbent"] or mk["cpsat_incumbent"] or mk["elapsed_found"]) else 0) + (1 if mk["vehicle_route"] else 0)
                if score > best_sample_score:
                    best_sample_score = score
                    sample_fp = fp

            lines.append(
                f"| `{m_key}` | {len(fps)} | {n_meta} | {n_json} | {n_v} | {n_veh} | {n_lb} | {n_inc} | {n_fnd} |"
            )
            samples_to_print.append((m_key, sample_fp))

        lines.append("\n### Representative Key Lines per Method\n")
        for m_key, sfp in samples_to_print:
            lines.append(f"#### `{m_key}` — sample `{os.path.basename(sfp)}`")
            lines.append("```text")
            lines.extend(_extract_sample_lines(sfp, max_lines=args.sample_lines))
            lines.append("```\n")

    report_txt = "\n".join(lines) + "\n"
    print(report_txt)
    if args.out_dir:
        os.makedirs(args.out_dir, exist_ok=True)
        inv_path = os.path.join(args.out_dir, "inventory.md")
        with open(inv_path, "w", encoding="utf-8", newline="\n") as f:
            f.write(report_txt)
        print(f"[Inventory] Saved to {inv_path}")
    return 0


# ===========================================================================
# Parsing helpers for full analysis mode (a), (b), (c)
# ===========================================================================
def _load_cached_instance(
    cache: Dict[Tuple[str, int, int, int], iv.IndependentInstance],
    csv_dir: str,
    inst_name: str,
    k_val: int,
    reqs: int,
    vehs: int,
) -> iv.IndependentInstance:
    key = (inst_name, k_val, reqs, vehs)
    if key not in cache:
        cache[key] = iv.IndependentInstance(
            pdp_name=inst_name, k=k_val, csv_dir=csv_dir, num_reqs=reqs, num_vehs=vehs
        )
    return cache[key]


def compute_fleet_metrics(
    inst: iv.IndependentInstance,
    veh_sol: Dict[int, Dict[str, List]],
) -> dict:
    """
    Compute fleet utilization, requests per vehicle, and per-vehicle peak load
    ratio directly from the verified solution (arcs + requests per vehicle).
    """
    n_vehs = inst.num_vehs
    depot = inst.depot

    active_vehs = 0
    reqs_per_active: List[int] = []
    peak_ratios_active: List[float] = []
    total_reqs_served = 0
    total_demand_served = 0
    total_fleet_cap = sum(inst.vehicles[t][0] for t in range(n_vehs))
    active_fleet_cap = 0

    for t in range(n_vehs):
        entry = veh_sol.get(t, {"arcs": [], "requests": []})
        reqs = list(entry.get("requests", []))
        arcs = list(entry.get("arcs", []))
        cap_t = inst.vehicles[t][0]

        if not reqs:
            continue

        active_vehs += 1
        active_fleet_cap += cap_t
        reqs_per_active.append(len(reqs))
        total_reqs_served += len(reqs)
        total_demand_served += sum(inst.requests[r][1] for r in reqs)

        # Trace route from depot to compute peak onboard load ratio
        out_map = {int(u): int(v) for (u, v) in arcs}
        cur = depot
        steps = 0
        load = 0
        max_load = 0
        while cur in out_map and steps <= len(arcs):
            nxt = out_map[cur]
            steps += 1
            if nxt == depot:
                break
            for r in reqs:
                _, q_r, pk, dp = inst.requests[r]
                if pk == nxt and dp != nxt:
                    load += q_r
                elif dp == nxt and pk != nxt:
                    load -= q_r
            if load > max_load:
                max_load = load
            cur = nxt

        ratio = (max_load / cap_t) if cap_t > 0 else 0.0
        peak_ratios_active.append(ratio)

    return {
        "total_vehicles": n_vehs,
        "active_vehicles": active_vehs,
        "fleet_utilization": round(active_vehs / n_vehs, 4) if n_vehs > 0 else 0.0,
        "reqs_total": inst.num_reqs,
        "reqs_served": total_reqs_served,
        "req_acceptance_rate": round(total_reqs_served / inst.num_reqs, 4) if inst.num_reqs > 0 else 0.0,
        "reqs_per_active_veh_mean": round(statistics.mean(reqs_per_active), 4) if reqs_per_active else 0.0,
        "reqs_per_active_veh_median": round(statistics.median(reqs_per_active), 4) if reqs_per_active else 0.0,
        "reqs_per_active_veh_min": min(reqs_per_active) if reqs_per_active else 0,
        "reqs_per_active_veh_max": max(reqs_per_active) if reqs_per_active else 0,
        "reqs_per_all_veh_mean": round(total_reqs_served / n_vehs, 4) if n_vehs > 0 else 0.0,
        "peak_load_ratio_mean": round(statistics.mean(peak_ratios_active), 4) if peak_ratios_active else 0.0,
        "peak_load_ratio_median": round(statistics.median(peak_ratios_active), 4) if peak_ratios_active else 0.0,
        "peak_load_ratio_max": round(max(peak_ratios_active), 4) if peak_ratios_active else 0.0,
        "peak_load_ratio_min": round(min(peak_ratios_active), 4) if peak_ratios_active else 0.0,
        "demand_to_active_cap_ratio": round(total_demand_served / active_fleet_cap, 4) if active_fleet_cap > 0 else 0.0,
        "demand_to_total_cap_ratio": round(total_demand_served / total_fleet_cap, 4) if total_fleet_cap > 0 else 0.0,
    }


def extract_trajectories(
    out_path: str,
    method: str,
    inst: iv.IndependentInstance,
) -> Tuple[List[dict], dict]:
    """
    Extract primal & dual bound time series from a single `.out` solver log.
    Returns (events, run_meta) where each event has:
      time_s, kind ('primal'|'dual'|'both'|'final'), primal_obj, dual_bound, gap_pct.
    """
    txt = open(out_path, "r", encoding="utf-8", errors="replace").read()
    w_rev_csv = sum(r[0] for r in inst.requests)

    events: List[Tuple[float, str, Optional[float], Optional[float]]] = []
    final_obj: Optional[float] = None
    final_bound: Optional[float] = None
    total_time: Optional[float] = None
    is_optimal = False
    is_timeout = False
    w_rev_used = w_rev_csv
    w_rev_mismatch = False

    if method.startswith("maxsat"):
        m_obj = re.search(r"\[UWrMaxSAT\] OBJ:\s*([-\d\.]+)", txt)
        if m_obj:
            final_obj = float(m_obj.group(1))
        else:
            m_ev = re.search(r"Objective Value\s*=\s*([-\d\.]+)", txt)
            if m_ev:
                final_obj = float(m_ev.group(1))

        m_bnd = re.search(r"\[UWrMaxSAT\] BOUND:\s*([-\d\.]+)", txt)
        if m_bnd:
            final_bound = float(m_bnd.group(1))

        m_wall = re.search(r"c \[PPDSP-WALL\]\s*([\d\.]+)\s*s", txt)
        m_cpu = re.search(r"c CPU time\s*:\s*([\d\.]+)\s*s", txt)
        if m_wall:
            total_time = float(m_wall.group(1))
        elif m_cpu:
            total_time = float(m_cpu.group(1))

        has_to = bool(re.search(r"Timeout reached|\[UWrMaxSAT\] Timeout", txt))
        has_opt = bool(re.search(r"OPTIMUM FOUND", txt))
        is_optimal = has_opt and (not has_to)
        is_timeout = not is_optimal

        # Parse line-by-line to capture both `c [Elapsed time] t s` + `c (Found|Next) solution: pen`
        # AND initial `c Found solution: pen` (without preceding elapsed line -> t=0.0)
        # AND `c [PPDSP-LB] t lb`
        pending_elapsed: Optional[float] = None
        last_penalty: Optional[int] = None
        primal_raw: List[Tuple[float, int]] = []
        lb_raw: List[Tuple[float, int]] = []

        re_el = re.compile(r"^c \[Elapsed time\]\s*([\d\.]+)\s*s")
        re_fs = re.compile(r"^c\s+(?:c\s+)?(?:Found|Next)\s+solution:\s*(\d+)")
        re_lb = re.compile(r"^c \[PPDSP-LB\]\s*([\d\.]+)\s+(\d+)")

        for ln in txt.splitlines():
            s = ln.strip()
            m_e = re_el.match(s)
            if m_e:
                pending_elapsed = float(m_e.group(1))
                continue
            m_f = re_fs.match(s)
            if m_f:
                pen = int(m_f.group(1))
                t_val = pending_elapsed if pending_elapsed is not None else 0.0
                primal_raw.append((t_val, pen))
                last_penalty = pen
                pending_elapsed = None
                continue
            m_l = re_lb.match(s)
            if m_l:
                lb_raw.append((float(m_l.group(1)), int(m_l.group(2))))
                continue
            # Clear stale pending_elapsed if unrelated lines intervene
            if s and not s.startswith("c [PPDSP-DEBUG]"):
                pending_elapsed = None

        # Cross-check W_rev = OBJ + Found solution vs CSV sum(p_r)
        if final_obj is not None and last_penalty is not None:
            w_rev_log = int(round(final_obj)) + last_penalty
            if abs(w_rev_log - w_rev_csv) > 1:
                w_rev_mismatch = True
                w_rev_used = w_rev_log

        for t_val, pen in primal_raw:
            events.append((t_val, "primal", float(w_rev_used - pen), None))
        for t_val, lb_val in lb_raw:
            events.append((t_val, "dual", None, float(w_rev_used - lb_val)))

        if final_bound is None and lb_raw:
            final_bound = float(w_rev_used - lb_raw[-1][1])
        if is_optimal and final_obj is not None:
            final_bound = final_obj
        if total_time is None:
            all_ts = [e[0] for e in events]
            total_time = max(all_ts) if all_ts else 0.0
        if final_obj is not None or final_bound is not None:
            events.append((total_time, "final", final_obj, final_bound))

    elif method == "cpsat":
        m_obj = re.search(r"\[CP-SAT\] FINAL OBJ:\s*([-\d\.]+)", txt)
        m_bnd = re.search(r"\[CP-SAT\] BEST BOUND:\s*([-\d\.]+)", txt)
        m_rt = re.search(r"\[CP-SAT\] Total Runtime:\s*([\d\.]+)\s*sec", txt)
        if m_obj:
            final_obj = float(m_obj.group(1))
        if m_bnd:
            final_bound = float(m_bnd.group(1))
        if m_rt:
            total_time = float(m_rt.group(1))
        is_optimal = bool(re.search(r"\[CP-SAT\] Status:\s*OPTIMAL", txt))
        is_timeout = not is_optimal

        for m_inc in re.finditer(
            r"\[Incumbent\s+\d+\]\s*Time:\s*([\d\.]+)s\s*\|\s*Obj:\s*([-\d\.]+)\s*\|\s*Bound:\s*([-\d\.]+)",
            txt,
        ):
            events.append((float(m_inc.group(1)), "both", float(m_inc.group(2)), float(m_inc.group(3))))

        if total_time is None:
            total_time = events[-1][0] if events else 0.0
        if final_obj is not None or final_bound is not None:
            events.append((total_time, "final", final_obj, final_bound))

    else:
        # Gurobi MIP configurations: static, hybrid_path, hybrid_node, full_path, full_node
        m_obj = re.search(r"\[Gurobi.*?\] BEST OBJ:\s*([-\d\.]+)", txt)
        m_bnd = re.search(r"\[Gurobi.*?\] BEST BOUND:\s*([-\d\.]+)", txt)
        m_rt = re.search(r"\[Gurobi.*?\] Runtime:\s*([\d\.]+)\s*sec", txt)
        if m_obj:
            final_obj = float(m_obj.group(1))
        if m_bnd:
            final_bound = float(m_bnd.group(1))
        else:
            m_fb = re.search(r"Best objective\s+-,\s*best bound\s+([-\d\.eE+]+)", txt)
            if m_fb:
                final_bound = float(m_fb.group(1))
        if m_rt:
            total_time = float(m_rt.group(1))
        is_optimal = bool(re.search(r"\[Gurobi.*?\] Status:\s*2\b", txt))
        is_timeout = not is_optimal

        # 1) Callback `[Incumbent] Time: 12.34s | Obj: 90542.0 | Bound: 94000.0 | Gap: ...`
        for m_inc in re.finditer(
            r"\[Incumbent\]\s*Time:\s*([\d\.]+)s\s*\|\s*Obj:\s*([-\d\.eE+]+)(?:\s*\|\s*Bound:\s*([-\d\.eE+]+))?",
            txt,
        ):
            t_v = float(m_inc.group(1))
            o_v = float(m_inc.group(2))
            b_v = float(m_inc.group(3)) if m_inc.group(3) else None
            if b_v is not None and abs(b_v) > 1e20:
                b_v = None
            events.append((t_v, "both" if b_v is not None else "primal", o_v, b_v))

        # 2) Also parse native Gurobi progress table rows if printed to stdout (captures bound updates even without new incumbent!)
        # Example: `   0     0 329086.000   12   38 280000.000 329086.000  17.5%     -   15s`
        # or       `H    0     0                    285000.000 329086.000  15.4%     -    2s`
        re_grb_row = re.compile(
            r"^\s*[H*]?\s*\d+\s+\d+\s+(?:[-\d\.eE+]+|infeasible|cutoff)?\s*\d*\s*\d*\s+"
            r"([-\d\.eE+]+|-)\s+([-\d\.eE+]+|-)\s+(?:[\d\.]+%|-)\s+(?:[\d\.]+|-)\s+(\d+)s\s*$"
        )
        for ln in txt.splitlines():
            mg = re_grb_row.match(ln)
            if not mg:
                continue
            inc_s, bnd_s, sec_s = mg.group(1), mg.group(2), mg.group(3)
            t_v = float(sec_s)
            o_v = None if inc_s == "-" else float(inc_s)
            b_v = None if bnd_s == "-" else float(bnd_s)
            if o_v is not None and abs(o_v) > 1e20:
                o_v = None
            if b_v is not None and abs(b_v) > 1e20:
                b_v = None
            if o_v is not None or b_v is not None:
                kind = "both" if (o_v is not None and b_v is not None) else ("primal" if o_v is not None else "dual")
                events.append((t_v, kind, o_v, b_v))

        if total_time is None:
            total_time = events[-1][0] if events else 0.0
        if final_obj is not None or final_bound is not None:
            events.append((total_time, "final", final_obj, final_bound))

    # Sort events chronologically and maintain running monotone best primal / tightest dual bound
    kind_order = {"primal": 0, "dual": 1, "both": 2, "final": 3}
    events.sort(key=lambda e: (e[0], kind_order.get(e[1], 9)))

    cur_primal: Optional[float] = None
    cur_dual: Optional[float] = None
    traj_rows: List[dict] = []

    for t_val, kind, p_val, d_val in events:
        if p_val is not None:
            if cur_primal is None or p_val > cur_primal:
                cur_primal = p_val
        if d_val is not None:
            if cur_dual is None or d_val < cur_dual:
                cur_dual = d_val

        # Use current monotone envelope for gap calculation
        gap_pct: Optional[float] = None
        if cur_primal is not None and cur_dual is not None and cur_primal > 0:
            gap_pct = max(0.0, (cur_dual - cur_primal) / cur_primal * 100.0)

        traj_rows.append({
            "time_s": round(t_val, 3),
            "kind": kind,
            "primal_obj": round(cur_primal, 3) if cur_primal is not None else "",
            "dual_bound": round(cur_dual, 3) if cur_dual is not None else "",
            "gap_pct": round(gap_pct, 3) if gap_pct is not None else "",
        })

    meta = {
        "final_obj": final_obj,
        "final_bound": final_bound,
        "total_time_s": total_time,
        "is_optimal": is_optimal,
        "is_timeout": is_timeout,
        "w_rev_csv": w_rev_csv,
        "w_rev_used": w_rev_used,
        "w_rev_mismatch": w_rev_mismatch,
    }
    return traj_rows, meta


def _pearson(xs: Sequence[float], ys: Sequence[float]) -> Optional[float]:
    n = len(xs)
    if n < 3:
        return None
    mx = sum(xs) / n
    my = sum(ys) / n
    num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    dx = math.sqrt(sum((x - mx) ** 2 for x in xs))
    dy = math.sqrt(sum((y - my) ** 2 for y in ys))
    if dx == 0.0 or dy == 0.0:
        return None
    return num / (dx * dy)


def _ranks(vals: Sequence[float]) -> List[float]:
    indexed = sorted(enumerate(vals), key=lambda p: p[1])
    out = [0.0] * len(vals)
    i = 0
    while i < len(indexed):
        j = i
        while j + 1 < len(indexed) and indexed[j + 1][1] == indexed[i][1]:
            j += 1
        avg_r = (i + j) / 2.0 + 1.0
        for k in range(i, j + 1):
            out[indexed[k][0]] = avg_r
        i = j + 1
    return out


def _spearman(xs: Sequence[float], ys: Sequence[float]) -> Optional[float]:
    if len(xs) < 3:
        return None
    return _pearson(_ranks(xs), _ranks(ys))


# ===========================================================================
# Mode 2: Full Analysis
# ===========================================================================
def run_full_analysis(args) -> int:
    t0 = time.monotonic()
    out_dir = os.path.abspath(args.out_dir)
    os.makedirs(out_dir, exist_ok=True)
    csv_dir = os.path.abspath(args.csv_dir)

    allowed_methods = set(
        x.strip() for x in args.methods.split(",") if x.strip()
    ) if args.methods else set(CANONICAL_METHODS)

    # 1. Discover logs & auxiliary .meta / .sol.json files
    # Priority order: maxsat_dir overrides mip_dir for maxsat_* methods!
    meta_index: Dict[str, str] = {}
    json_index: Dict[str, str] = {}
    for d in [args.mip_dir, args.meta_dir, args.maxsat_dir] + (args.extra_dirs or []):
        if not d or not os.path.isdir(d):
            continue
        for fp in scan_directory_tree(d, recursive=args.recursive):
            b = os.path.basename(fp)
            if b.endswith(".meta"):
                meta_index[b] = fp
            elif b.endswith(".sol.json"):
                json_index[b] = fp

    # Map (instance, k, method) -> (out_path, reqs, vehs, source_tag)
    run_map: Dict[Tuple[str, int, str], Tuple[str, int, int, str]] = {}

    def register_dir(d: Optional[str], source_tag: str, method_filter=None):
        if not d or not os.path.isdir(d):
            return
        for fp in scan_directory_tree(d, recursive=args.recursive):
            parsed = parse_filename(fp)
            if parsed is None:
                continue
            inst_name, reqs, vehs, k_val, method, ext_kind = parsed
            if ext_kind != "out":
                continue
            if method not in allowed_methods:
                continue
            if method_filter is not None and not method_filter(method):
                continue
            run_map[(inst_name, k_val, method)] = (fp, reqs, vehs, source_tag)

    # First register mip_dir (MIP/CP-SAT, and MaxSAT if maxsat_dir is omitted)
    register_dir(args.mip_dir, "mip_dir")
    # Then register maxsat_dir (MaxSAT logs here override those in mip_dir)
    register_dir(args.maxsat_dir, "maxsat_dir", method_filter=lambda m: m.startswith("maxsat"))
    for idx, d in enumerate(args.extra_dirs or [], 1):
        register_dir(d, f"extra_dir_{idx}")

    run_keys = sorted(run_map.keys())
    total_runs = len(run_keys)
    print(f"[Analyze] Discovered {total_runs} canonical production runs to process (single process).", flush=True)
    if total_runs == 0:
        print("[Error] No canonical `ppdsp_*_r*v*k*_*.out` logs found. Run with `--inventory` first.", file=sys.stderr)
        return 1

    inst_cache: Dict[Tuple[str, int, int, int], iv.IndependentInstance] = {}
    verify_rows: List[dict] = []
    fleet_rows: List[dict] = []
    traj_all_rows: List[dict] = []

    # Per-run trajectory storage for Time-to-Target computation
    per_inst_method_traj: Dict[Tuple[str, int], Dict[str, List[Tuple[float, float]]]] = defaultdict(dict)
    per_inst_best_obj: Dict[Tuple[str, int], float] = {}

    # Detailed verification diagnostics by method
    verif_stats: Dict[str, Counter] = defaultdict(Counter)
    w_rev_mismatches: List[str] = []

    for idx, (inst_name, k_val, method) in enumerate(run_keys, 1):
        out_path, reqs, vehs, src_tag = run_map[(inst_name, k_val, method)]
        if idx == 1 or idx % 100 == 0 or idx == total_runs:
            print(
                f"  [{idx:4d}/{total_runs}] {inst_name} k={k_val} {method} ({time.monotonic()-t0:.1f}s)",
                flush=True,
            )

        try:
            inst = _load_cached_instance(inst_cache, csv_dir, inst_name, k_val, reqs, vehs)
        except Exception as exc:
            verify_rows.append({
                "instance": inst_name, "k": k_val, "method": method,
                "reported_obj": "", "recomputed_obj": "", "ok": False,
                "violations": f"missing_instance_csv:{exc}",
            })
            verif_stats[method]["missing_csv"] += 1
            continue

        # ---- (c) Extract primal & dual trajectories ----
        traj_rows, run_meta = extract_trajectories(out_path, method, inst)
        if run_meta["w_rev_mismatch"]:
            w_rev_mismatches.append(f"{inst_name} k={k_val} {method}")

        primal_series: List[Tuple[float, float]] = []
        for tr in traj_rows:
            traj_all_rows.append({
                "instance": inst_name, "reqs": reqs, "vehs": vehs, "k": k_val,
                "method": method,
                "time_s": tr["time_s"], "kind": tr["kind"],
                "primal_obj": tr["primal_obj"], "dual_bound": tr["dual_bound"],
                "gap_pct": tr["gap_pct"],
            })
            if tr["primal_obj"] != "":
                primal_series.append((float(tr["time_s"]), float(tr["primal_obj"])))
        per_inst_method_traj[(inst_name, k_val)][method] = primal_series

        f_obj = run_meta["final_obj"]
        if f_obj is not None:
            prev_best = per_inst_best_obj.get((inst_name, k_val), -1e18)
            if f_obj > prev_best:
                per_inst_best_obj[(inst_name, k_val)] = f_obj

        # ---- (a) Independent verification ----
        base = os.path.basename(out_path)
        stem = base[:-4]
        json_path = json_index.get(stem + ".sol.json")
        meta_path = meta_index.get(stem + ".meta")

        has_sol = False
        veh_sol = None
        rep_obj: Optional[float] = f_obj
        adapter_used = "none"
        unverifiable_reason: Optional[str] = None

        if json_path and os.path.exists(json_path):
            adapter_used = "json"
            has_sol, veh_sol, rep_obj, _ = iv.load_json_solution(json_path)
            if not has_sol:
                unverifiable_reason = "no_incumbent"
        elif method.startswith("maxsat"):
            if meta_path and os.path.exists(meta_path):
                adapter_used = "maxsat"
                has_sol, veh_sol, rep_obj = iv.load_maxsat_solution(out_path, meta_path)
                if not has_sol:
                    # Distinguish genuine no-incumbent vs missing v-line despite reported OBJ
                    if f_obj is not None:
                        # Fallback to log_routes if printed
                        hs2, vs2, ro2 = iv.load_log_routes_solution(out_path, inst.depot)
                        if hs2 and vs2 is not None:
                            adapter_used = "log_routes_fallback"
                            has_sol, veh_sol, rep_obj = hs2, vs2, ro2
                        else:
                            unverifiable_reason = "unverifiable_missing_v_and_routes"
                    else:
                        unverifiable_reason = "no_incumbent"
            else:
                # No .meta file found -> fallback to log_routes if route lines exist
                hs2, vs2, ro2 = iv.load_log_routes_solution(out_path, inst.depot)
                if hs2 and vs2 is not None:
                    adapter_used = "log_routes_no_meta"
                    has_sol, veh_sol, rep_obj = hs2, vs2, ro2
                elif f_obj is None:
                    unverifiable_reason = "no_incumbent"
                else:
                    unverifiable_reason = "unverifiable_missing_meta_and_routes"
        else:
            # MIP / CP-SAT without .sol.json -> check printed `Vehicle X:` route lines
            adapter_used = "log_routes"
            has_sol, veh_sol, rep_obj = iv.load_log_routes_solution(out_path, inst.depot)
            if not has_sol:
                if f_obj is None:
                    unverifiable_reason = "no_incumbent"
                else:
                    unverifiable_reason = "unverifiable_no_route_lines_in_log"

        if not has_sol or veh_sol is None:
            reason = unverifiable_reason or "no_incumbent"
            verify_rows.append({
                "instance": inst_name, "k": k_val, "method": method,
                "reported_obj": "" if rep_obj is None else (int(rep_obj) if float(rep_obj).is_integer() else rep_obj),
                "recomputed_obj": "",
                "ok": False,
                "violations": reason,
            })
            verif_stats[method][reason] += 1
            continue

        ok, recomp_obj, viols = iv.verify_solution(inst, veh_sol, reported_obj=rep_obj)
        verify_rows.append({
            "instance": inst_name,
            "k": k_val,
            "method": method,
            "reported_obj": "" if rep_obj is None else (int(rep_obj) if float(rep_obj).is_integer() else rep_obj),
            "recomputed_obj": recomp_obj,
            "ok": ok,
            "violations": "; ".join(viols),
        })
        if ok:
            verif_stats[method]["pass"] += 1
            verif_stats[method][f"pass_via_{adapter_used}"] += 1
            if recomp_obj > 0:
                verif_stats[method]["pass_pos_obj"] += 1
            elif recomp_obj == 0:
                verif_stats[method]["pass_empty_zero"] += 1
        else:
            verif_stats[method]["fail"] += 1

        # ---- (b) Fleet statistics ----
        fm = compute_fleet_metrics(inst, veh_sol)
        sol_kind = "positive" if recomp_obj > 0 else ("empty_zero" if recomp_obj == 0 else "negative")
        fleet_rows.append({
            "instance": inst_name,
            "set": inst_name.split("-")[0],
            "reqs": reqs,
            "k": k_val,
            "method": method,
            "verified_ok": ok,
            "adapter": adapter_used,
            "sol_kind": sol_kind,
            "obj": recomp_obj,
            "profit_per_active_veh": round(recomp_obj / fm["active_vehicles"], 2) if fm["active_vehicles"] > 0 else 0.0,
            **fm,
        })

    # ---- Compute Time-to-Target (90%, 95%, 99% of best profit across methods) ----
    ttt_rows: List[dict] = []
    targets = (0.90, 0.95, 0.99)
    for (inst_name, k_val) in sorted(per_inst_method_traj.keys()):
        best_obj = per_inst_best_obj.get((inst_name, k_val), 0.0)
        for method, series in sorted(per_inst_method_traj[(inst_name, k_val)].items()):
            final_p = series[-1][1] if series else None
            row = {
                "instance": inst_name,
                "set": inst_name.split("-")[0],
                "k": k_val,
                "method": method,
                "best_obj_across_methods": round(best_obj, 3) if best_obj > 0 else 0.0,
                "method_final_obj": round(final_p, 3) if final_p is not None else "",
            }
            for pct in targets:
                lbl = int(round(pct * 100))
                if best_obj <= 0:
                    row[f"target_{lbl}"] = ""
                    row[f"time_to_{lbl}_s"] = ""
                    row[f"reached_{lbl}"] = False
                    continue
                thr = best_obj * pct
                row[f"target_{lbl}"] = round(thr, 3)
                t_hit: Optional[float] = None
                for t_s, p_v in series:
                    if p_v >= thr - 1e-9:
                        t_hit = t_s
                        break
                row[f"time_to_{lbl}_s"] = round(t_hit, 3) if t_hit is not None else ""
                row[f"reached_{lbl}"] = (t_hit is not None)
            ttt_rows.append(row)

    # ---- Write the 4 CSV deliverables ----
    verify_csv = os.path.join(out_dir, "verify_production.csv")
    iv.write_verification_csv(verify_rows, verify_csv)

    fleet_csv = os.path.join(out_dir, "fleet_stats.csv")
    fleet_cols = [
        "instance", "set", "reqs", "k", "method", "verified_ok", "adapter", "sol_kind",
        "obj", "profit_per_active_veh", "total_vehicles", "active_vehicles",
        "fleet_utilization", "reqs_total", "reqs_served", "req_acceptance_rate",
        "reqs_per_active_veh_mean", "reqs_per_active_veh_median",
        "reqs_per_active_veh_min", "reqs_per_active_veh_max",
        "reqs_per_all_veh_mean", "peak_load_ratio_mean", "peak_load_ratio_median",
        "peak_load_ratio_max", "peak_load_ratio_min",
        "demand_to_active_cap_ratio", "demand_to_total_cap_ratio",
    ]
    with open(fleet_csv, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fleet_cols)
        w.writeheader()
        w.writerows(fleet_rows)

    traj_csv = os.path.join(out_dir, "trajectories.csv")
    traj_cols = ["instance", "reqs", "vehs", "k", "method", "time_s", "kind", "primal_obj", "dual_bound", "gap_pct"]
    with open(traj_csv, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=traj_cols)
        w.writeheader()
        w.writerows(traj_all_rows)

    ttt_csv = os.path.join(out_dir, "time_to_target.csv")
    ttt_cols = [
        "instance", "set", "k", "method", "best_obj_across_methods", "method_final_obj",
        "target_90", "time_to_90_s", "reached_90",
        "target_95", "time_to_95_s", "reached_95",
        "target_99", "time_to_99_s", "reached_99",
    ]
    with open(ttt_csv, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=ttt_cols)
        w.writeheader()
        w.writerows(ttt_rows)

    # ---- Build concise report.md ----
    rep_lines: List[str] = []
    rep_lines.append("# Production Log Analysis Report\n")
    rep_lines.append(f"- Total runs processed: **{total_runs}** (elapsed: {time.monotonic()-t0:.2f}s)")
    rep_lines.append(f"- Trajectory rows exported: **{len(traj_all_rows):,}**")
    if w_rev_mismatches:
        rep_lines.append(f"- **[Warn]** `W_rev` mismatch between CSV and log on {len(w_rev_mismatches)} run(s): {', '.join(w_rev_mismatches[:5])}")
    rep_lines.append("")

    # Section A: Verification Summary
    rep_lines.append("## (a) Independent Solution Verification Summary\n")
    rep_lines.append("| Method | Total | PASS (`obj>0`) | PASS (`obj==0`) | FAIL (violation) | No Incumbent | Unverifiable (missing routes/meta) | Missing CSV |")
    rep_lines.append("| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
    methods_present = sorted(verif_stats.keys(), key=lambda m: CANONICAL_METHODS.index(m) if m in CANONICAL_METHODS else 999)
    for m in methods_present:
        st = verif_stats[m]
        n_tot = sum(1 for r in verify_rows if r["method"] == m)
        n_unver = (
            st["unverifiable_no_route_lines_in_log"]
            + st["unverifiable_missing_meta_and_routes"]
            + st["unverifiable_missing_v_and_routes"]
        )
        rep_lines.append(
            f"| `{m}` | {n_tot} | {st['pass_pos_obj']} | {st['pass_empty_zero']} | "
            f"{st['fail']} | {st['no_incumbent']} | {n_unver} | {st['missing_csv']} |"
        )

    # Detail any real verification failures
    real_fails = [
        r for r in verify_rows
        if (not r["ok"]) and (not str(r["violations"]).startswith(("no_incumbent", "unverifiable_", "missing_instance_csv")))
    ]
    if real_fails:
        rep_lines.append(f"\n### Real Verification Failures ({len(real_fails)})\n")
        for r in real_fails[:30]:
            rep_lines.append(f"- `{r['instance']}` k={r['k']} `{r['method']}`: rep={r['reported_obj']} recomp={r['recomputed_obj']} | `{r['violations']}`")
    else:
        rep_lines.append("\n- **Real constraint/objective violations: 0** across all verifiable solutions.\n")

    # Section B: Fleet Statistics & Correlation with Profit
    rep_lines.append("## (b) Fleet Utilization & Capacity Load Statistics\n")
    rep_lines.append("| Method | N (verified) | Mean Active Vehs | Mean Fleet Util. | Mean Reqs/Active Veh | Mean Peak Load Ratio | Corr(Util, Profit) r / rho | Corr(PeakLoad, Profit) r / rho |")
    rep_lines.append("| :--- | ---: | ---: | ---: | ---: | ---: | :---: | :---: |")
    for m in methods_present:
        sub = [r for r in fleet_rows if r["method"] == m and r["verified_ok"]]
        if not sub:
            rep_lines.append(f"| `{m}` | 0 | - | - | - | - | - | - |")
            continue
        m_act = statistics.mean(r["active_vehicles"] for r in sub)
        m_util = statistics.mean(r["fleet_utilization"] for r in sub)
        m_rpa = statistics.mean(r["reqs_per_active_veh_mean"] for r in sub)
        m_plr = statistics.mean(r["peak_load_ratio_mean"] for r in sub)
        objs = [float(r["obj"]) for r in sub]
        utils = [float(r["fleet_utilization"]) for r in sub]
        plrs = [float(r["peak_load_ratio_mean"]) for r in sub]
        ru, su = _pearson(utils, objs), _spearman(utils, objs)
        rp, sp = _pearson(plrs, objs), _spearman(plrs, objs)
        u_str = f"{ru:.3f} / {su:.3f}" if (ru is not None and su is not None) else "-"
        p_str = f"{rp:.3f} / {sp:.3f}" if (rp is not None and sp is not None) else "-"
        rep_lines.append(
            f"| `{m}` | {len(sub)} | {m_act:.2f} | {m_util*100:.1f}% | {m_rpa:.2f} | {m_plr*100:.1f}% | {u_str} | {p_str} |"
        )

    # Pooled correlation across all verified runs
    all_ok_fleet = [r for r in fleet_rows if r["verified_ok"]]
    if len(all_ok_fleet) >= 3:
        objs = [float(r["obj"]) for r in all_ok_fleet]
        utils = [float(r["fleet_utilization"]) for r in all_ok_fleet]
        plrs = [float(r["peak_load_ratio_mean"]) for r in all_ok_fleet]
        ru, su = _pearson(utils, objs), _spearman(utils, objs)
        rp, sp = _pearson(plrs, objs), _spearman(plrs, objs)
        if ru is not None and su is not None:
            rep_lines.append(f"\n- Pooled across all {len(all_ok_fleet)} verified runs: Fleet Utilization vs. Profit Pearson $r={ru:.3f}$, Spearman $\\rho={su:.3f}$.")
        if rp is not None and sp is not None:
            rep_lines.append(f"- Pooled across all {len(all_ok_fleet)} verified runs: Mean Peak Load Ratio vs. Profit Pearson $r={rp:.3f}$, Spearman $\\rho={sp:.3f}$.\n")

    # Section C: Time-to-Target Summary
    rep_lines.append("## (c) Time-to-Target Summary (90% / 95% / 99% of Best Profit Across Methods)\n")
    rep_lines.append("| Method | Total | Reached 90% (Med s) | Reached 95% (Med s) | Reached 99% (Med s) |")
    rep_lines.append("| :--- | ---: | :---: | :---: | :---: |")
    for m in methods_present:
        sub = [r for r in ttt_rows if r["method"] == m]
        if not sub:
            continue
        cells = []
        for lbl in (90, 95, 99):
            hits = [float(r[f"time_to_{lbl}_s"]) for r in sub if r[f"reached_{lbl}"] and r[f"time_to_{lbl}_s"] != ""]
            med = f"{statistics.median(hits):.2f}s" if hits else "-"
            cells.append(f"{len(hits)}/{len(sub)} ({med})")
        rep_lines.append(f"| `{m}` | {len(sub)} | {cells[0]} | {cells[1]} | {cells[2]} |")

    rep_md = os.path.join(out_dir, "report.md")
    with open(rep_md, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(rep_lines) + "\n")

    print(f"\n[Done] Outputs written to {out_dir}/:")
    print(f"  - {verify_csv}")
    print(f"  - {fleet_csv}")
    print(f"  - {traj_csv}")
    print(f"  - {ttt_csv}")
    print(f"  - {rep_md}")
    return 0


def main():
    parser = argparse.ArgumentParser(
        description="Single-process read-only production log analyzer for PPDSP"
    )
    parser.add_argument("--inventory", action="store_true", help="Step 1: scan directories, report log counts/formats and print sample lines")
    parser.add_argument("--csv_dir", type=str, default=".", help="Directory containing the 4 benchmark CSVs per instance")
    parser.add_argument("--maxsat_dir", type=str, default=None, help="Directory with MaxSAT .out (and .meta) logs")
    parser.add_argument("--mip_dir", type=str, default=None, help="Directory with MIP and CP-SAT .out logs")
    parser.add_argument("--meta_dir", type=str, default=None, help="Optional separate directory containing MaxSAT .meta files")
    parser.add_argument("--extra_dirs", nargs="*", default=None, help="Optional additional log directories")
    parser.add_argument("--recursive", action="store_true", help="Scan subdirectories recursively")
    parser.add_argument("--methods", type=str, default=None, help="Optional comma-separated subset of methods to analyze")
    parser.add_argument("--out_dir", type=str, default="production_analysis_out", help="Output directory for CSVs and report.md")
    parser.add_argument("--sample_lines", type=int, default=25, help="Max sample key lines per method in --inventory mode (default: 25)")

    args = parser.parse_args()
    if args.inventory:
        sys.exit(run_inventory(args))
    if not args.maxsat_dir and not args.mip_dir and not args.extra_dirs:
        parser.error("Provide at least one of --maxsat_dir, --mip_dir, or --extra_dirs.")
    sys.exit(run_full_analysis(args))


if __name__ == "__main__":
    main()
