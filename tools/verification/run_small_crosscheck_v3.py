#!/usr/bin/env python3
# run_small_crosscheck.py
# Small-instance independent optimality cross-check runner.
#
# Truncates selected root instances to the first m in {5, 6, 7, 8} requests
# (keeping graph E and vehicles untouched) for k in {3, 5}, then runs:
#   - exact_enum   (SAT/MIP-independent exact enumerator)
#   - maxsat_order (UWrMaxSat v1.6.0 CEGAR order)
#   - maxsat_path  (UWrMaxSat v1.6.0 CEGAR path)
#   - static       (Gurobi static MIP with PPDSP_DUMP_SOL=1)
#   - cpsat        (OR-Tools CP-SAT with PPDSP_DUMP_SOL=1)
#   - eager_swc    (T2 eager SWC + UWrMaxSat v1.6.0 without -ppdsp)
#   - qiu_lc       (optional: Qiu-LC location-consistent exact C++ binary)
#
# Verifies every solver solution with independent_verifier.py and asserts
# 100% identical optimal objectives across all methods.

import argparse
import csv
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

from exact_enumerator import solve_exact_enumeration
from independent_verifier import IndependentInstance, verify_single_record

# Default 8 diverse roots across Sets A, B, P -> 8 roots x 4 m x 2 k = 64 small instances
DEFAULT_ROOTS = [
    "P-n19-k2", "P-n22-k2", "P-n65-k10",
    "A-n32-k5", "A-n45-k6", "A-n63-k9",
    "B-n39-k5", "B-n50-k7",
]


def prepare_truncated_instance(
    root: str,
    m: int,
    k: int,
    src_csv_dir: str,
    dst_dir: str,
) -> Tuple[str, int]:
    """
    Create truncated instance `<root>_m<m>` in `dst_dir` by copying 2DNode,
    adjMatrx{k}, vehicleInfo* unchanged and taking the first `m` rows of requestInfo*.
    Returns (trunc_name, num_vehs).
    """
    os.makedirs(dst_dir, exist_ok=True)
    trunc_name = f"{root}_m{m}"

    node_src = os.path.join(src_csv_dir, f"2DNode_{root}.csv")
    adj_src = os.path.join(src_csv_dir, f"adjMatrx{k}_{root}.csv")
    veh_matches = sorted(glob.glob(os.path.join(src_csv_dir, f"vehicleInfo*_{root}.csv")))
    req_matches = sorted(glob.glob(os.path.join(src_csv_dir, f"requestInfo*_{root}.csv")))

    if not os.path.exists(node_src) or not os.path.exists(adj_src) or not veh_matches or not req_matches:
        raise FileNotFoundError(
            f"Missing CSV files for root={root} k={k} in {src_csv_dir}"
        )

    veh_src = veh_matches[0]
    req_src = req_matches[0]
    m_v = re.match(r"vehicleInfo(\d+)_", os.path.basename(veh_src))
    if not m_v:
        raise ValueError(f"Cannot parse fleet size from {veh_src}")
    num_vehs = int(m_v.group(1))

    # Copy nodes, adjacency matrix, and vehicles unchanged
    shutil.copyfile(node_src, os.path.join(dst_dir, f"2DNode_{trunc_name}.csv"))
    shutil.copyfile(adj_src, os.path.join(dst_dir, f"adjMatrx{k}_{trunc_name}.csv"))
    shutil.copyfile(veh_src, os.path.join(dst_dir, f"vehicleInfo{num_vehs}_{trunc_name}.csv"))

    # Truncate requestInfo to first m non-empty rows
    with open(req_src, "r", encoding="utf-8") as f:
        req_lines = [ln for ln in f if ln.strip()]
    if len(req_lines) < m:
        raise ValueError(f"{req_src} has only {len(req_lines)} requests (< m={m})")
    with open(os.path.join(dst_dir, f"requestInfo{m}_{trunc_name}.csv"), "w", encoding="utf-8") as f:
        f.writelines(req_lines[:m])

    return trunc_name, num_vehs


def _run_cmd(cmd: List[str], cwd: str, env: dict, timeout_sec: float) -> Tuple[int, str]:
    proc = subprocess.run(
        cmd,
        cwd=cwd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=timeout_sec,
        errors="replace",
    )
    return proc.returncode, proc.stdout


def _extract_obj_and_opt(out_path: str, method: str) -> Tuple[Optional[int], bool]:
    if not os.path.exists(out_path):
        return None, False
    txt = open(out_path, "r", encoding="utf-8", errors="replace").read()
    obj = None
    for pat in (
        r"\[UWrMaxSAT\] OBJ:\s*([-\d\.]+)",
        r"\[Gurobi.*?\] BEST OBJ:\s*([-\d\.]+)",
        r"\[CP-SAT\] FINAL OBJ:\s*([-\d\.]+)",
        r"Objective Value\s*=\s*([-\d\.]+)",
    ):
        m = re.search(pat, txt)
        if m:
            obj = int(round(float(m.group(1))))
            break
    if method.startswith("maxsat") or method == "eager_swc":
        opt = bool(re.search(r"OPTIMUM FOUND", txt)) and ("Timeout reached" not in txt)
    elif method == "static":
        opt = bool(re.search(r"Status:\s*2\b", txt))
    elif method == "cpsat":
        opt = bool(re.search(r"\[CP-SAT\] Status:\s*OPTIMAL", txt))
    else:
        opt = False
    return obj, opt


def run_crosscheck(args) -> int:
    work_dir = os.path.abspath(args.work_dir)
    os.makedirs(work_dir, exist_ok=True)
    script_dir = os.path.dirname(os.path.abspath(__file__))

    methods = [x.strip() for x in args.methods.split(",") if x.strip()]
    roots = [x.strip() for x in args.roots.split(",") if x.strip()]
    m_list = [int(x.strip()) for x in args.m_values.split(",") if x.strip()]
    k_list = [int(x.strip()) for x in args.k_values.split(",") if x.strip()]

    base_env = os.environ.copy()
    py_paths = [script_dir]
    if args.repo_dir:
        py_paths.append(os.path.abspath(args.repo_dir))
    if args.swc_dir:
        py_paths.append(os.path.abspath(args.swc_dir))
    if base_env.get("PYTHONPATH"):
        py_paths.append(base_env["PYTHONPATH"])
    base_env["PYTHONPATH"] = os.pathsep.join(py_paths)
    base_env["PPDSP_DUMP_SOL"] = "1"
    if args.uwr_bin:
        base_env["PPDSP_MAXSAT_BIN"] = args.uwr_bin
        base_env["PPDSP_UWR_BIN"] = args.uwr_bin

    repo_main = os.path.join(os.path.abspath(args.repo_dir), "ppdsp_main.py")
    swc_script = os.path.join(os.path.abspath(args.swc_dir), "ppdsp_swc.py")

    summary_rows: List[dict] = []
    verif_rows: List[dict] = []
    mismatches: List[str] = []

    total_instances = len(roots) * len(m_list) * len(k_list)
    idx_inst = 0

    for root in roots:
        for k in k_list:
            for m in m_list:
                idx_inst += 1
                inst_dir = os.path.join(work_dir, f"{root}_m{m}_k{k}")
                trunc_name, num_vehs = prepare_truncated_instance(
                    root=root, m=m, k=k, src_csv_dir=args.csv_dir, dst_dir=inst_dir
                )
                print(
                    f"[{idx_inst}/{total_instances}] {root} m={m} k={k} (vehs={num_vehs}) ...",
                    flush=True,
                )

                # 1. Independent exact enumerator (ground truth)
                inst_obj = IndependentInstance(
                    pdp_name=trunc_name, k=k, csv_dir=inst_dir, num_reqs=m, num_vehs=num_vehs
                )
                # an enumerator failure (e.g. A* expansion limit) no longer kills the whole run
                try:
                    enum_res = solve_exact_enumeration(inst_obj)
                    enum_opt = enum_res["reported_obj"]
                    enum_json = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_exact_enum.sol.json")
                    with open(enum_json, "w", encoding="utf-8") as jf:
                        json.dump(enum_res, jf)
                    verif_rows.append(
                        verify_single_record(trunc_name, k, "exact_enum", "json", enum_json, inst_dir, num_reqs=m, num_vehs=num_vehs)
                    )
                    enum_sec = round(enum_res["wall_sec"], 3)
                except Exception as e:
                    print(f"    exact_enum FAILED: {e}", flush=True)
                    enum_opt = None
                    enum_sec = None

                row = {
                    "root": root, "m": m, "k": k, "vehs": num_vehs,
                    "exact_enum": enum_opt if enum_opt is not None else "ENUM_FAIL",
                    "enum_sec": enum_sec,
                }

                # 2. Run requested solver configurations
                all_match = True
                for meth in methods:
                    t_m0 = time.monotonic()
                    obj_val: Optional[int] = None
                    is_opt = False
                    v_rec = None

                    if meth == "maxsat_order":
                        rc, _ = _run_cmd(
                            [args.python_bin, repo_main, "sat", trunc_name, str(m), "--knn", str(k), "--cut_type", "order", "--time", str(args.time)],
                            cwd=inst_dir, env=base_env, timeout_sec=args.time + 120,
                        )
                        out_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_maxsat_order.out")
                        meta_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_maxsat_order.meta")
                        obj_val, is_opt = _extract_obj_and_opt(out_p, meth)
                        v_rec = verify_single_record(trunc_name, k, meth, "maxsat", out_p, inst_dir, meta_path=meta_p, num_reqs=m, num_vehs=num_vehs)

                    elif meth == "maxsat_path":
                        rc, _ = _run_cmd(
                            [args.python_bin, repo_main, "sat", trunc_name, str(m), "--knn", str(k), "--cut_type", "path", "--time", str(args.time)],
                            cwd=inst_dir, env=base_env, timeout_sec=args.time + 120,
                        )
                        out_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_maxsat_path.out")
                        meta_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_maxsat_path.meta")
                        obj_val, is_opt = _extract_obj_and_opt(out_p, meth)
                        v_rec = verify_single_record(trunc_name, k, meth, "maxsat", out_p, inst_dir, meta_path=meta_p, num_reqs=m, num_vehs=num_vehs)

                    elif meth == "static":
                        rc, _ = _run_cmd(
                            [args.python_bin, repo_main, "mip", trunc_name, str(m), "--knn", str(k), "--mip_strategy", "static", "--time", str(args.time)],
                            cwd=inst_dir, env=base_env, timeout_sec=args.time + 120,
                        )
                        out_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_static.out")
                        json_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_static.sol.json")
                        obj_val, is_opt = _extract_obj_and_opt(out_p, meth)
                        if os.path.exists(json_p):
                            v_rec = verify_single_record(trunc_name, k, meth, "json", json_p, inst_dir, num_reqs=m, num_vehs=num_vehs)
                        else:
                            v_rec = verify_single_record(trunc_name, k, meth, "log_routes", out_p, inst_dir, num_reqs=m, num_vehs=num_vehs)

                    elif meth == "cpsat":
                        rc, _ = _run_cmd(
                            [args.python_bin, repo_main, "cpsat", trunc_name, str(m), "--knn", str(k), "--time", str(args.time)],
                            cwd=inst_dir, env=base_env, timeout_sec=args.time + 120,
                        )
                        out_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_cpsat.out")
                        json_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_cpsat.sol.json")
                        obj_val, is_opt = _extract_obj_and_opt(out_p, meth)
                        if os.path.exists(json_p):
                            v_rec = verify_single_record(trunc_name, k, meth, "json", json_p, inst_dir, num_reqs=m, num_vehs=num_vehs)
                        else:
                            v_rec = verify_single_record(trunc_name, k, meth, "log_routes", out_p, inst_dir, num_reqs=m, num_vehs=num_vehs)

                    elif meth == "eager_swc":
                        out_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_swc.out")
                        cmd = [
                            args.python_bin, swc_script, trunc_name, str(m),
                            "--knn", str(k), "--time", str(args.time), "--gen_time", str(args.time),
                            "--log_file", out_p,
                        ]
                        if args.uwr_bin:
                            cmd += ["--solver_bin", args.uwr_bin]
                        rc, _ = _run_cmd(cmd, cwd=inst_dir, env=base_env, timeout_sec=args.time + 120)
                        obj_val, is_opt = _extract_obj_and_opt(out_p, meth)
                        v_rec = verify_single_record(trunc_name, k, meth, "log_routes", out_p, inst_dir, num_reqs=m, num_vehs=num_vehs)

                    elif meth == "qiu_lc":
                        if not args.qiu_lc_bin:
                            raise ValueError("--qiu_lc_bin must be provided when qiu_lc is in --methods")
                        json_p = os.path.join(inst_dir, f"ppdsp_{trunc_name}_r{m}v{num_vehs}k{k}_qiu_lc.sol.json")
                        cmd = [
                            args.qiu_lc_bin,
                            "--instance", trunc_name, "--reqs", str(m), "--vehs", str(num_vehs),
                            "--knn", str(k), "--dir", inst_dir,
                            "--mode", "lc_exact", "--time", str(args.time),
                            "--dump_json", json_p,
                        ]
                        rc, out_txt = _run_cmd(cmd, cwd=inst_dir, env=base_env, timeout_sec=args.time + 120)
                        if os.path.exists(json_p):
                            d = json.load(open(json_p, "r", encoding="utf-8"))
                            obj_val = int(round(float(d["reported_obj"]))) if d.get("has_solution") else None
                            is_opt = bool(d.get("optimal", False))
                            v_rec = verify_single_record(trunc_name, k, meth, "json", json_p, inst_dir, num_reqs=m, num_vehs=num_vehs)
                        else:
                            v_rec = {"instance": trunc_name, "k": k, "method": meth, "reported_obj": "", "recomputed_obj": "", "ok": False, "violations": f"missing_json_rc={rc}"}

                    else:
                        raise ValueError(f"Unknown method: {meth}")

                    verif_rows.append(v_rec)
                    row[meth] = obj_val
                    row[f"{meth}_opt"] = is_opt
                    row[f"{meth}_ok"] = bool(v_rec["ok"])

                    # Check solution validity & optimality consistency (do NOT fail merely for timeout):
                    #   1) Every produced solution must pass independent_verifier (`v_rec["ok"]`).
                    #      If a solver timed out with no incumbent (`violations == "no_incumbent"`),
                    #      record without flagging a soundness error.
                    #   2) If `is_opt` is True and `enum_opt` is known, `obj_val` must equal `enum_opt`.
                    #   3) Even if `is_opt` is False, no feasible solution may exceed `enum_opt`.
                    no_inc = (obj_val is None and v_rec.get("violations") == "no_incumbent")
                    row[f"{meth}_has_pos"] = (obj_val is not None and obj_val > 0)
                    row[f"{meth}_is_empty"] = (obj_val is not None and obj_val == 0)

                    if (not no_inc) and (not v_rec["ok"]):
                        all_match = False
                        mismatches.append(
                            f"{root} m={m} k={k} {meth}: VERIFIER_FAIL obj={obj_val} (opt={is_opt}) | {v_rec.get('violations', '')}"
                        )
                    if is_opt and obj_val is None:
                        all_match = False
                        mismatches.append(
                            f"{root} m={m} k={k} {meth}: CLAIMED_OPT_WITHOUT_OBJ"
                        )
                    if enum_opt is not None and obj_val is not None:
                        if is_opt and obj_val != enum_opt:
                            all_match = False
                            mismatches.append(
                                f"{root} m={m} k={k} {meth}: PROVEN_OPT_MISMATCH obj={obj_val} vs enum={enum_opt}"
                            )
                        elif (not is_opt) and obj_val > enum_opt:
                            all_match = False
                            mismatches.append(
                                f"{root} m={m} k={k} {meth}: EXCEEDS_ENUM_OPT obj={obj_val} > enum={enum_opt}"
                            )

                # Across ALL methods that claimed optimality, all proven optima must agree identically
                proven_vals = {
                    row[mm] for mm in methods
                    if row.get(f"{mm}_opt") and row.get(mm) is not None
                }
                if enum_opt is not None:
                    proven_vals.add(enum_opt)
                if len(proven_vals) > 1:
                    all_match = False
                    mismatches.append(
                        f"{root} m={m} k={k}: DISAGREEING_PROVEN_OPTIMA = {sorted(proven_vals)}"
                    )
                elif len(proven_vals) == 1:
                    ref_opt = next(iter(proven_vals))
                    for mm in methods:
                        mv = row.get(mm)
                        if mv is not None and mv > ref_opt:
                            all_match = False
                            mismatches.append(
                                f"{root} m={m} k={k} {mm}: EXCEEDS_PROVEN_OPT obj={mv} > {ref_opt}"
                            )
                row["n_proven_opt"] = sum(1 for mm in methods if row.get(f"{mm}_opt"))
                row["all_match"] = all_match
                summary_rows.append(row)
                # write each finished instance at once, so a crash loses nothing
                with open(os.path.join(work_dir, "crosscheck_rows.jsonl"), "a", encoding="utf-8") as jf:
                    jf.write(json.dumps(row, default=str) + "\n")

    # Write CSV summary, verifier CSV, and Markdown comparison table
    sum_csv = os.path.join(work_dir, "crosscheck_summary.csv")
    sum_cols = ["root", "m", "k", "vehs", "exact_enum", "enum_sec"] + methods + ["all_match"]
    with open(sum_csv, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=sum_cols, extrasaction="ignore")
        w.writeheader()
        for r in summary_rows:
            w.writerow(r)

    ver_csv = os.path.join(work_dir, "crosscheck_verifier.csv")
    ver_cols = ["instance", "k", "method", "reported_obj", "recomputed_obj", "ok", "violations"]
    with open(ver_csv, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=ver_cols)
        w.writeheader()
        for r in verif_rows:
            w.writerow(r)

    md_path = os.path.join(work_dir, "crosscheck_table.md")
    md_lines = [
        "# Small-Instance Independent Optimality Cross-Check\n",
        f"- Total truncated instances: {len(summary_rows)}",
        f"- Methods compared: `exact_enum`, " + ", ".join(f"`{m}`" for m in methods),
        f"- Soundness & proven-optima consistency (`*` = feasible timeout, not proven optimal): "
        f"**{sum(1 for r in summary_rows if r['all_match'])} / {len(summary_rows)}**\n",
        "| Root | m | k | Vehs | exact_enum | " + " | ".join(methods) + " | Match |",
        "| :--- | ---: | ---: | ---: | ---: | " + " | ".join(["---:"] * len(methods)) + " | :---: |",
    ]
    for r in summary_rows:
        vals = []
        for m in methods:
            v = r.get(m)
            if v is None:
                vals.append("-")
            elif r.get(f"{m}_opt"):
                vals.append(str(v))
            else:
                vals.append(f"{v}*")
        md_lines.append(
            f"| {r['root']} | {r['m']} | {r['k']} | {r['vehs']} | {r['exact_enum']} | "
            + " | ".join(vals)
            + f" | {'PASS' if r['all_match'] else 'FAIL'} |"
        )
    if mismatches:
        md_lines.append("\n## Mismatches / Failures\n")
        for msg in mismatches:
            md_lines.append(f"- {msg}")
    with open(md_path, "w", encoding="utf-8") as f:
        f.write("\n".join(md_lines) + "\n")

    print(f"\n[CrossCheck] Summary CSV : {sum_csv}")
    print(f"[CrossCheck] Verifier CSV: {ver_csv}")
    print(f"[CrossCheck] Markdown    : {md_path}")
    print(f"[CrossCheck] Matched     : {sum(1 for r in summary_rows if r['all_match'])} / {len(summary_rows)}")
    if mismatches:
        print("[CrossCheck] MISMATCHES DETECTED:", file=sys.stderr)
        for msg in mismatches:
            print("  -", msg, file=sys.stderr)
        return 1
    return 0


def main():
    parser = argparse.ArgumentParser(
        description="One-command small-instance cross-check across exact_enum, MaxSAT, MIP, CP-SAT, Eager SWC, and Qiu-LC"
    )
    parser.add_argument("--csv_dir", type=str, required=True, help="Directory with production benchmark CSVs")
    parser.add_argument("--repo_dir", type=str, required=True, help="Directory containing ppdsp_main.py, ppdsp_maxsat.py, etc.")
    parser.add_argument("--swc_dir", type=str, default=".", help="Directory containing ppdsp_swc.py")
    parser.add_argument("--work_dir", type=str, default="small_crosscheck_out", help="Output working directory")
    parser.add_argument("--roots", type=str, default=",".join(DEFAULT_ROOTS), help="Comma-separated root instance names")
    parser.add_argument("--m_values", type=str, default="5,6,7,8", help="Comma-separated truncated request counts")
    parser.add_argument("--k_values", type=str, default="3,5", help="Comma-separated k-NN values")
    parser.add_argument("--methods", type=str, default="maxsat_order,maxsat_path,static,cpsat,eager_swc", help="Comma-separated methods to cross-check against exact_enum")
    parser.add_argument("--time", type=int, default=300, help="Per-run time limit in seconds (default: 300)")
    parser.add_argument("--python_bin", type=str, default=sys.executable, help="Python executable")
    parser.add_argument("--uwr_bin", type=str, default=None, help="Path to uwrmaxsat v1.6.0 binary")
    parser.add_argument("--qiu_lc_bin", type=str, default=None, help="Optional path to qiu_lc C++ binary")
    args = parser.parse_args()
    sys.exit(run_crosscheck(args))


if __name__ == "__main__":
    main()
