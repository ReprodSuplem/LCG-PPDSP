#!/usr/bin/env python3
# independent_verifier.py
# Completely independent solution verifier for PPDSP derived directly from
# the MIP formulation Eqs. (1)-(9).
#
# ZERO reuse of PPDSP_utils.decodeModel / checkOverload / evaluateSolution or
# PPDSP_reform. Uses Python standard library only.
#
# Supported solution adapters:
#   1) maxsat     : UWrMaxSat / RC2 / SWC `.out` (v-line) + `.meta` variable table
#   2) json       : Standardized JSON dump (from PPDSP_DUMP_SOL=1 MIP/CP-SAT,
#                   exact_enumerator.py, or Qiu-LC)
#   3) log_routes : Fallback parser for archived MIP / CP-SAT `.out` route logs
#
# CSV Output columns:
#   instance,k,method,reported_obj,recomputed_obj,ok,violations

import argparse
import csv
import glob
import json
import math
import os
import re
import sys
from typing import Dict, List, Optional, Sequence, Tuple


def my_round_int(x: float) -> int:
    """Half-up integer rounding identical to genSoftClause / MIP objective."""
    return int((x * 2 + 1) // 2)


class IndependentInstance:
    """Standalone PPDSP instance loaded directly from the 4 benchmark CSV files."""

    def __init__(
        self,
        pdp_name: str,
        k: int,
        csv_dir: str = ".",
        num_reqs: Optional[int] = None,
        num_vehs: Optional[int] = None,
    ):
        self.pdp_name = pdp_name
        self.k = int(k)
        self.csv_dir = csv_dir

        # Locate the 4 CSV files
        node_path = os.path.join(csv_dir, f"2DNode_{pdp_name}.csv")
        adj_path = os.path.join(csv_dir, f"adjMatrx{self.k}_{pdp_name}.csv")

        if num_vehs is None:
            veh_matches = sorted(glob.glob(os.path.join(csv_dir, f"vehicleInfo*_{pdp_name}.csv")))
            if not veh_matches:
                raise FileNotFoundError(f"No vehicleInfo*_{pdp_name}.csv found in {csv_dir}")
            veh_path = veh_matches[0]
        else:
            veh_path = os.path.join(csv_dir, f"vehicleInfo{num_vehs}_{pdp_name}.csv")

        if num_reqs is None:
            req_matches = sorted(glob.glob(os.path.join(csv_dir, f"requestInfo*_{pdp_name}.csv")))
            if not req_matches:
                raise FileNotFoundError(f"No requestInfo*_{pdp_name}.csv found in {csv_dir}")
            req_path = req_matches[0]
        else:
            req_path = os.path.join(csv_dir, f"requestInfo{num_reqs}_{pdp_name}.csv")

        for p in (node_path, adj_path, veh_path, req_path):
            if not os.path.exists(p):
                raise FileNotFoundError(f"Missing instance CSV: {p}")

        # 1. Coordinates (no header)
        self.coords: List[Tuple[float, float]] = []
        with open(node_path, "r", encoding="utf-8", newline="") as f:
            for row in csv.reader(f):
                if not row or not row[0].strip():
                    continue
                self.coords.append((float(row[0]), float(row[1])))
        self.num_nodes = len(self.coords)
        self.depot = self.num_nodes - 1  # customer nodes: 0 .. depot-1

        # 2. Adjacency matrix E (no header)
        self.adj: List[List[int]] = []
        with open(adj_path, "r", encoding="utf-8", newline="") as f:
            for row in csv.reader(f):
                if not row or not row[0].strip():
                    continue
                self.adj.append([my_round_int(float(v)) for v in row if v.strip() != ""])
        if len(self.adj) != self.num_nodes or any(len(r) != self.num_nodes for r in self.adj):
            raise ValueError(
                f"Adjacency matrix shape mismatch for {pdp_name}: "
                f"{len(self.adj)} rows vs {self.num_nodes} nodes"
            )

        # 3. Travel distance matrix via direct Euclidean distances + Floyd-Warshall
        INF = 999999
        dist = [[INF] * self.num_nodes for _ in range(self.num_nodes)]
        for i in range(self.num_nodes):
            xi, yi = self.coords[i]
            for j in range(self.num_nodes):
                a = self.adj[i][j]
                if a == 0:
                    dist[i][j] = INF
                elif a == 2:
                    dist[i][j] = 0
                elif a == 1:
                    xj, yj = self.coords[j]
                    dist[i][j] = my_round_int(math.hypot(xi - xj, yi - yj))
                else:
                    raise ValueError(f"Unexpected adjMatrx entry {a} at ({i},{j})")

        for mid in range(self.num_nodes):
            d_mid = dist[mid]
            for i in range(self.num_nodes):
                d_i = dist[i]
                dim = d_i[mid]
                if dim >= INF:
                    continue
                for j in range(self.num_nodes):
                    cand = dim + d_mid[j]
                    if cand < d_i[j]:
                        d_i[j] = cand
        self.dist_matrix = dist

        # 4. Vehicles (CSV has header row: id, capacity, cost_factor)
        self.vehicles: List[Tuple[int, float]] = []
        with open(veh_path, "r", encoding="utf-8", newline="") as f:
            rows = list(csv.reader(f))
        start_idx = 0
        if rows:
            try:
                float(rows[0][1])
            except (ValueError, IndexError):
                start_idx = 1  # skip header
        for row in rows[start_idx:]:
            if not row or len(row) < 3 or not row[1].strip():
                continue
            cap = my_round_int(float(row[1]))
            cost_factor = float(row[2])
            self.vehicles.append((cap, cost_factor))
        self.num_vehs = len(self.vehicles)

        # 5. Requests (no header: profit, demand, pickup, dropoff)
        self.requests: List[Tuple[int, int, int, int]] = []
        with open(req_path, "r", encoding="utf-8", newline="") as f:
            for row in csv.reader(f):
                if not row or len(row) < 4 or not row[0].strip():
                    continue
                p_r = my_round_int(float(row[0]))
                q_r = my_round_int(float(row[1]))
                pk = my_round_int(float(row[2]))
                dp = my_round_int(float(row[3]))
                self.requests.append((p_r, q_r, pk, dp))
        self.num_reqs = len(self.requests)

    def arc_cost(self, veh_id: int, u: int, v: int) -> int:
        cost_factor = self.vehicles[veh_id][1]
        return my_round_int(cost_factor * self.dist_matrix[u][v])


def verify_solution(
    inst: IndependentInstance,
    vehicles_sol: Dict[int, Dict[str, Sequence]],
    reported_obj: Optional[float] = None,
    obj_tol: float = 1e-6,
) -> Tuple[bool, Optional[int], List[str]]:
    """
    Independently verify a candidate PPDSP solution against MIP Eqs. (1)-(9).

    Args:
        inst: IndependentInstance loaded from CSVs.
        vehicles_sol: dict mapping veh_id -> {"arcs": [(u, v), ...], "requests": [r, ...]}.
        reported_obj: optional solver-reported objective to cross-check.

    Returns:
        (ok, recomputed_obj, violations)
    """
    violations: List[str] = []
    depot = inst.depot
    n_nodes = inst.num_nodes
    n_vehs = inst.num_vehs
    n_reqs = inst.num_reqs

    # Check vehicle IDs
    for t in vehicles_sol:
        if not isinstance(t, int) or t < 0 or t >= n_vehs:
            violations.append(f"invalid_vehicle_id:{t}")

    global_served: Dict[int, int] = {}  # req -> first vehicle that served it
    total_profit = 0
    total_cost = 0

    for t in range(n_vehs):
        entry = vehicles_sol.get(t, {"arcs": [], "requests": []})
        raw_arcs = list(entry.get("arcs", []))
        raw_reqs = list(entry.get("requests", []))
        cap_t = inst.vehicles[t][0]

        # ---- Check 4 (part A): valid request IDs & duplicates within/across vehicles ----
        seen_local_reqs = set()
        valid_reqs: List[int] = []
        for r in raw_reqs:
            if not isinstance(r, int) or r < 0 or r >= n_reqs:
                violations.append(f"v{t}:invalid_request_id:{r}")
                continue
            if r in seen_local_reqs:
                violations.append(f"v{t}:duplicate_request_same_vehicle:{r}")
                continue
            seen_local_reqs.add(r)
            valid_reqs.append(r)
            if r in global_served:
                violations.append(
                    f"req{r}:assigned_multiple_vehicles:v{global_served[r]}_and_v{t}"
                )
            else:
                global_served[r] = t
            total_profit += inst.requests[r][0]

        # ---- Check 1: arcs in E, valid endpoints, no self-loops, no duplicate arcs ----
        seen_arcs = set()
        clean_arcs: List[Tuple[int, int]] = []
        out_map: Dict[int, List[int]] = {}
        in_map: Dict[int, List[int]] = {}

        for arc in raw_arcs:
            if len(arc) != 2:
                violations.append(f"v{t}:malformed_arc:{arc}")
                continue
            u, v = int(arc[0]), int(arc[1])
            if u < 0 or u >= n_nodes or v < 0 or v >= n_nodes:
                violations.append(f"v{t}:arc_node_out_of_range:({u},{v})")
                continue
            if u == v:
                violations.append(f"v{t}:self_loop_arc:({u},{v})")
                continue
            if (u, v) in seen_arcs:
                violations.append(f"v{t}:duplicate_arc:({u},{v})")
                continue
            seen_arcs.add((u, v))
            if inst.adj[u][v] == 0:
                violations.append(f"v{t}:arc_not_in_E:({u},{v})")
            clean_arcs.append((u, v))
            out_map.setdefault(u, []).append(v)
            in_map.setdefault(v, []).append(u)
            total_cost += inst.arc_cost(t, u, v)

        # ---- Check 2: simple cycle from depot to depot, each node visited <= 1 ----
        if not clean_arcs:
            if valid_reqs:
                violations.append(f"v{t}:requests_assigned_on_empty_route:{valid_reqs}")
            continue

        # Check degree = 1 (in and out) for every active node
        active_nodes = set(out_map.keys()) | set(in_map.keys())
        deg_ok = True
        for node in sorted(active_nodes):
            odeg = len(out_map.get(node, []))
            ideg = len(in_map.get(node, []))
            if odeg > 1:
                violations.append(f"v{t}:out_degree_gt1:node{node}={odeg}")
                deg_ok = False
            if ideg > 1:
                violations.append(f"v{t}:in_degree_gt1:node{node}={ideg}")
                deg_ok = False
            if odeg != ideg:
                violations.append(f"v{t}:flow_imbalance:node{node}(in={ideg},out={odeg})")
                deg_ok = False

        if depot not in out_map or depot not in in_map:
            violations.append(f"v{t}:route_missing_depot_incident_arc")
            continue

        # Trace simple cycle starting at depot (without using PPDSP_utils)
        traced_nodes: List[int] = []  # customer nodes in visit order
        traced_arc_count = 0
        visited_customers: Dict[int, int] = {}
        cur = depot
        cycle_valid = deg_ok

        while traced_arc_count < len(clean_arcs):
            nxts = out_map.get(cur, [])
            if len(nxts) != 1:
                cycle_valid = False
                break
            nxt = nxts[0]
            traced_arc_count += 1
            if nxt == depot:
                cur = depot
                break
            if nxt in visited_customers:
                violations.append(f"v{t}:duplicate_node_visit:node{nxt}")
                cycle_valid = False
                break
            visited_customers[nxt] = len(traced_nodes)
            traced_nodes.append(nxt)
            cur = nxt

        if cur != depot:
            violations.append(f"v{t}:route_does_not_return_to_depot")
            cycle_valid = False
        if traced_arc_count != len(clean_arcs):
            violations.append(
                f"v{t}:disconnected_subtour:traced={traced_arc_count}_vs_total_arcs={len(clean_arcs)}"
            )
            cycle_valid = False

        if not cycle_valid:
            continue

        # ---- Check 3: pickup & dropoff on route + precedence f(r) before g(r) ----
        for r in valid_reqs:
            _, _, pk, dp = inst.requests[r]
            if pk not in visited_customers:
                violations.append(f"v{t}:req{r}:pickup_node_not_visited:{pk}")
            if dp not in visited_customers:
                violations.append(f"v{t}:req{r}:dropoff_node_not_visited:{dp}")
            if pk in visited_customers and dp in visited_customers:
                if pk != dp and not (visited_customers[pk] < visited_customers[dp]):
                    violations.append(
                        f"v{t}:req{r}:precedence_violated:pk={pk}(pos={visited_customers[pk]})_dp={dp}(pos={visited_customers[dp]})"
                    )

        # ---- Check 5: node-by-node capacity check (Eq. (9)) ----
        load = 0
        for node in traced_nodes:
            delta_pick = 0
            delta_drop = 0
            for r in valid_reqs:
                _, q_r, pk, dp = inst.requests[r]
                if pk == node:
                    delta_pick += q_r
                if dp == node:
                    delta_drop += q_r
            load += (delta_pick - delta_drop)
            if load < 0:
                violations.append(f"v{t}:negative_load_at_node{node}:{load}")
            if load > cap_t:
                violations.append(f"v{t}:capacity_exceeded_at_node{node}:{load}>{cap_t}")
        if load != 0:
            violations.append(f"v{t}:nonzero_final_load_at_depot:{load}")

    # ---- Check 6: profit objective recomputation & cross-check ----
    recomputed_obj = total_profit - total_cost
    if reported_obj is not None:
        if abs(recomputed_obj - float(reported_obj)) > obj_tol:
            violations.append(
                f"obj_mismatch:reported={reported_obj}_recomputed={recomputed_obj}"
            )

    return (len(violations) == 0), recomputed_obj, violations


# ===========================================================================
# Adapter 1: MaxSAT `.out` + `.meta`
# ===========================================================================
def parse_meta_file(meta_path: str) -> Tuple[int, int, int, Dict[int, Tuple]]:
    """
    Parse UWrMaxSat PPDSP `.meta` file independently.
    Returns (n_vehs, n_reqs, n_cust, id2var) where id2var maps vid -> ('x', t, o, d) or ('y', r, t).
    """
    with open(meta_path, "r", encoding="utf-8") as f:
        lines = [ln.strip() for ln in f if ln.strip()]
    hdr = lines[0].split()
    n_vehs, n_reqs, n_cust = int(hdr[0]), int(hdr[1]), int(hdr[2])

    section = ""
    id2var: Dict[int, Tuple] = {}
    for ln in lines[1:]:
        if ln.startswith("#"):
            parts = ln.split()
            section = parts[1] if len(parts) >= 2 else ""
            continue
        if section == "xVarList":
            t, o, d, vid = map(int, ln.split()[:4])
            if vid > 0:
                id2var[vid] = ("x", t, o, d)
        elif section == "yVarList":
            r, t, vid = map(int, ln.split()[:3])
            if vid > 0:
                id2var[vid] = ("y", r, t)
    return n_vehs, n_reqs, n_cust, id2var


def _parse_v_line(v_body: str, max_vid: int) -> List[int]:
    body = v_body.strip()
    if not body:
        return []
    toks = body.split()
    if len(toks) == 1 and len(toks[0]) > 1 and set(toks[0]).issubset({"0", "1"}):
        bits = toks[0]
        lim = min(len(bits), max_vid)
        return [i + 1 for i in range(lim) if bits[i] == "1"]
    pos: List[int] = []
    for tok in toks:
        if tok == "0":
            continue
        try:
            lit = int(tok)
        except ValueError:
            continue
        if 0 < lit <= max_vid:
            pos.append(lit)
    return pos


def load_maxsat_solution(
    out_path: str,
    meta_path: str,
) -> Tuple[bool, Optional[Dict[int, Dict[str, List]]], Optional[float]]:
    """
    Adapter 1: Read MaxSAT `.out` (v-line) + `.meta` (variable table).
    Returns (has_solution, vehicles_sol, reported_obj).
    """
    n_vehs, _, _, id2var = parse_meta_file(meta_path)
    max_vid = max(id2var.keys()) if id2var else 0

    content = open(out_path, "r", encoding="utf-8", errors="replace").read()

    # Extract reported objective
    reported_obj: Optional[float] = None
    m_obj = re.search(r"\[UWrMaxSAT\] OBJ:\s*([-\d\.]+)", content)
    if m_obj:
        reported_obj = float(m_obj.group(1))
    else:
        m_eval = re.search(r"Objective Value\s*=\s*([-\d\.]+)", content)
        if m_eval:
            reported_obj = float(m_eval.group(1))

    # Extract last v-line
    v_lines = [ln for ln in content.splitlines() if ln.startswith("v ") or ln.strip() == "v"]
    if not v_lines:
        return False, None, reported_obj

    pos_lits = _parse_v_line(v_lines[-1][1:], max_vid)
    vehicles_sol: Dict[int, Dict[str, List]] = {
        t: {"arcs": [], "requests": []} for t in range(n_vehs)
    }
    for vid in pos_lits:
        info = id2var.get(vid)
        if info is None:
            continue
        if info[0] == "x":
            _, t, o, d = info
            if o != d:
                vehicles_sol[t]["arcs"].append((o, d))
        elif info[0] == "y":
            _, r, t = info
            vehicles_sol[t]["requests"].append(r)

    return True, vehicles_sol, reported_obj


# ===========================================================================
# Adapter 2: Standardized JSON Solution Dump (MIP / CP-SAT / Enumerator / Qiu-LC)
# ===========================================================================
def load_json_solution(
    json_path: str,
) -> Tuple[bool, Optional[Dict[int, Dict[str, List]]], Optional[float], dict]:
    """
    Adapter 2: Read standardized JSON solution file:
      {
        "instance": "P-n19-k2", "k": 3, "method": "static",
        "reqs": 27, "vehs": 2, "reported_obj": 90542,
        "has_solution": true,
        "vehicles": [{"id": 0, "arcs": [[18, 3], ...], "requests": [0, 4]}, ...]
      }
    """
    with open(json_path, "r", encoding="utf-8") as f:
        data = json.load(f)

    has_sol = data.get("has_solution", data.get("vehicles") is not None)
    reported_obj = data.get("reported_obj")
    if reported_obj is not None:
        reported_obj = float(reported_obj)
    if not has_sol or data.get("vehicles") is None:
        return False, None, reported_obj, data

    vehicles_sol: Dict[int, Dict[str, List]] = {}
    for v_entry in data["vehicles"]:
        tid = int(v_entry["id"])
        arcs = [(int(a[0]), int(a[1])) for a in v_entry.get("arcs", [])]
        reqs = [int(r) for r in v_entry.get("requests", [])]
        vehicles_sol[tid] = {"arcs": arcs, "requests": reqs}
    return True, vehicles_sol, reported_obj, data


# ===========================================================================
# Adapter 3: Fallback parser for archived MIP / CP-SAT `.out` route logs
# ===========================================================================
def load_log_routes_solution(
    out_path: str,
    depot_id: int,
) -> Tuple[bool, Optional[Dict[int, Dict[str, List]]], Optional[float]]:
    """
    Fallback adapter for existing MIP/CP-SAT `.out` logs that already printed:
      Vehicle 0: Depot {0} → 3 {12} → Depot {0}, (requests = [0, 4])
    NOTE: Prefer Adapter 2 (`PPDSP_DUMP_SOL=1` JSON) for full subtour independence,
    since printed routes reflect printVehRoutes output.
    """
    content = open(out_path, "r", encoding="utf-8", errors="replace").read()

    reported_obj: Optional[float] = None
    for pat in (
        r"\[Gurobi.*?\] BEST OBJ:\s*([-\d\.]+)",
        r"\[CP-SAT\] FINAL OBJ:\s*([-\d\.]+)",
        r"\[UWrMaxSAT\] OBJ:\s*([-\d\.]+)",
        r"Objective Value\s*=\s*([-\d\.]+)",
    ):
        m = re.search(pat, content)
        if m:
            reported_obj = float(m.group(1))
            break

    veh_pattern = re.compile(r"^Vehicle\s+(\d+):\s*(.*?),\s*\(requests\s*=\s*\[([^\]]*)\]\)\s*$")
    vehicles_sol: Dict[int, Dict[str, List]] = {}
    found_any = False

    for ln in content.splitlines():
        m = veh_pattern.match(ln.strip())
        if not m:
            continue
        found_any = True
        tid = int(m.group(1))
        route_str = m.group(2).strip()
        reqs_str = m.group(3).strip()
        reqs = [int(x.strip()) for x in reqs_str.split(",") if x.strip()] if reqs_str else []

        arcs: List[Tuple[int, int]] = []
        if "→" in route_str or "->" in route_str:
            sep = "→" if "→" in route_str else "->"
            tokens = [tok.strip() for tok in route_str.split(sep)]
            nodes: List[int] = []
            for tok in tokens:
                base = tok.split("{")[0].strip()
                if base.lower() == "depot":
                    nodes.append(depot_id)
                else:
                    nodes.append(int(base))
            for i in range(len(nodes) - 1):
                arcs.append((nodes[i], nodes[i + 1]))

        vehicles_sol[tid] = {"arcs": arcs, "requests": reqs}

    if not found_any:
        return False, None, reported_obj
    return True, vehicles_sol, reported_obj


# ===========================================================================
# CLI & CSV Reporting
# ===========================================================================
def verify_single_record(
    instance_name: str,
    k: int,
    method: str,
    adapter: str,
    sol_path: str,
    csv_dir: str = ".",
    meta_path: Optional[str] = None,
    num_reqs: Optional[int] = None,
    num_vehs: Optional[int] = None,
) -> dict:
    inst = IndependentInstance(
        pdp_name=instance_name,
        k=k,
        csv_dir=csv_dir,
        num_reqs=num_reqs,
        num_vehs=num_vehs,
    )

    if adapter == "maxsat":
        if not meta_path:
            raise ValueError("--meta is required for adapter=maxsat")
        has_sol, veh_sol, rep_obj = load_maxsat_solution(sol_path, meta_path)
    elif adapter == "json":
        has_sol, veh_sol, rep_obj, _ = load_json_solution(sol_path)
    elif adapter == "log_routes":
        has_sol, veh_sol, rep_obj = load_log_routes_solution(sol_path, inst.depot)
    else:
        raise ValueError(f"Unknown adapter: {adapter}")

    if not has_sol or veh_sol is None:
        return {
            "instance": instance_name,
            "k": k,
            "method": method,
            "reported_obj": "" if rep_obj is None else rep_obj,
            "recomputed_obj": "",
            "ok": False,
            "violations": "no_incumbent",
        }

    ok, recomp_obj, viols = verify_solution(inst, veh_sol, reported_obj=rep_obj)
    return {
        "instance": instance_name,
        "k": k,
        "method": method,
        "reported_obj": "" if rep_obj is None else (int(rep_obj) if float(rep_obj).is_integer() else rep_obj),
        "recomputed_obj": recomp_obj,
        "ok": ok,
        "violations": "; ".join(viols),
    }


def _infer_from_filename(filename: str) -> Optional[Tuple[str, int, int, int, str]]:
    """Parse canonical filename `ppdsp_<inst>_r<R>v<V>k<K>_<method>.(out|sol.json)`."""
    m = re.match(
        r"ppdsp_(.*)_r(\d+)v(\d+)k(\d+)_(.*?)(?:\.sol\.json|\.out)$",
        os.path.basename(filename),
    )
    if not m:
        return None
    return m.group(1), int(m.group(2)), int(m.group(3)), int(m.group(4)), m.group(5)


def batch_verify_directory(
    batch_dir: str,
    csv_dir: str,
    meta_dir: Optional[str] = None,
) -> List[dict]:
    """
    Scan `batch_dir` for `.sol.json` and `.out` files and verify all solutions.
    Prefers `.sol.json` over `.out` when both exist for the same run; for MaxSAT `.out`,
    uses matching `.meta` file (looked up in batch_dir or meta_dir).
    """
    if meta_dir is None:
        meta_dir = batch_dir

    rows: List[dict] = []
    seen_keys = set()

    # 1. First verify all .sol.json files (exact, independent of printVehRoutes)
    for fn in sorted(os.listdir(batch_dir)):
        if not fn.endswith(".sol.json"):
            continue
        fp = os.path.join(batch_dir, fn)
        has_sol, veh_sol, rep_obj, data = load_json_solution(fp)
        parsed = _infer_from_filename(fn)
        inst_name = data.get("instance") or (parsed[0] if parsed else None)
        reqs = data.get("reqs") or (parsed[1] if parsed else None)
        vehs = data.get("vehs") or (parsed[2] if parsed else None)
        k_val = data.get("k") if data.get("k") is not None else (parsed[3] if parsed else None)
        method = data.get("method") or (parsed[4] if parsed else "json")
        if inst_name is None or k_val is None:
            continue
        key = (inst_name, int(k_val), str(method))
        seen_keys.add(key)
        rows.append(
            verify_single_record(
                instance_name=inst_name,
                k=int(k_val),
                method=str(method),
                adapter="json",
                sol_path=fp,
                csv_dir=csv_dir,
                num_reqs=int(reqs) if reqs is not None else None,
                num_vehs=int(vehs) if vehs is not None else None,
            )
        )

    # 2. Next verify `.out` files not already covered by `.sol.json`
    for fn in sorted(os.listdir(batch_dir)):
        if not fn.endswith(".out") or ".wcnf" in fn:
            continue
        parsed = _infer_from_filename(fn)
        if not parsed:
            continue
        inst_name, reqs, vehs, k_val, method = parsed
        key = (inst_name, k_val, method)
        if key in seen_keys:
            continue
        fp = os.path.join(batch_dir, fn)
        meta_cand_1 = os.path.join(batch_dir, fn[:-4] + ".meta")
        meta_cand_2 = os.path.join(meta_dir, fn[:-4] + ".meta")
        meta_path = meta_cand_1 if os.path.exists(meta_cand_1) else (meta_cand_2 if os.path.exists(meta_cand_2) else None)

        if method.startswith("maxsat") and meta_path is not None:
            adapter = "maxsat"
        else:
            adapter = "log_routes"
        rows.append(
            verify_single_record(
                instance_name=inst_name,
                k=k_val,
                method=method,
                adapter=adapter,
                sol_path=fp,
                csv_dir=csv_dir,
                meta_path=meta_path,
                num_reqs=reqs,
                num_vehs=vehs,
            )
        )
    return rows


def write_verification_csv(rows: Sequence[dict], out_csv: Optional[str] = None) -> None:
    fieldnames = [
        "instance", "k", "method", "reported_obj", "recomputed_obj", "ok", "violations"
    ]
    if out_csv:
        with open(out_csv, "w", encoding="utf-8", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for r in rows:
                writer.writerow(r)
    else:
        writer = csv.DictWriter(sys.stdout, fieldnames=fieldnames)
        writer.writeheader()
        for r in rows:
            writer.writerow(r)


def main():
    parser = argparse.ArgumentParser(
        description="Independent PPDSP Solution Verifier (MIP Eqs. (1)-(9), zero PPDSP_utils reuse)"
    )
    parser.add_argument("--csv_dir", type=str, default=".", help="Directory containing the 4 instance CSVs")
    parser.add_argument("--out_csv", type=str, default=None, help="Output CSV path (default: stdout)")

    # Single-file mode
    parser.add_argument("--adapter", type=str, choices=["maxsat", "json", "log_routes"], default=None)
    parser.add_argument("--sol", type=str, default=None, help="Solution file (.out or .sol.json)")
    parser.add_argument("--meta", type=str, default=None, help=".meta file (required for adapter=maxsat)")
    parser.add_argument("--instance", type=str, default=None, help="Instance name (e.g., P-n19-k2)")
    parser.add_argument("--k", type=int, default=None, help="k-NN parameter")
    parser.add_argument("--method", type=str, default="unknown", help="Method label for CSV")
    parser.add_argument("--reqs", type=int, default=None, help="Optional request count")
    parser.add_argument("--vehs", type=int, default=None, help="Optional vehicle count")

    # Batch mode
    parser.add_argument("--batch_dir", type=str, default=None, help="Batch-verify all .sol.json / .out files in directory")
    parser.add_argument("--meta_dir", type=str, default=None, help="Optional directory containing .meta files for batch mode")

    args = parser.parse_args()

    if args.batch_dir:
        rows = batch_verify_directory(args.batch_dir, args.csv_dir, args.meta_dir)
    elif args.adapter and args.sol:
        inst_name = args.instance
        k_val = args.k
        reqs = args.reqs
        vehs = args.vehs
        method = args.method
        if args.adapter == "json" and (inst_name is None or k_val is None):
            _, _, _, d = load_json_solution(args.sol)
            inst_name = inst_name or d.get("instance")
            k_val = k_val if k_val is not None else d.get("k")
            reqs = reqs if reqs is not None else d.get("reqs")
            vehs = vehs if vehs is not None else d.get("vehs")
            if method == "unknown" and d.get("method"):
                method = d["method"]
        if inst_name is None or k_val is None:
            parsed = _infer_from_filename(args.sol)
            if parsed:
                inst_name = inst_name or parsed[0]
                reqs = reqs if reqs is not None else parsed[1]
                vehs = vehs if vehs is not None else parsed[2]
                k_val = k_val if k_val is not None else parsed[3]
                if method == "unknown":
                    method = parsed[4]
        if inst_name is None or k_val is None:
            parser.error("Provide --instance and --k (or use canonical filename / JSON metadata).")
        rows = [
            verify_single_record(
                instance_name=inst_name,
                k=int(k_val),
                method=method,
                adapter=args.adapter,
                sol_path=args.sol,
                csv_dir=args.csv_dir,
                meta_path=args.meta,
                num_reqs=reqs,
                num_vehs=vehs,
            )
        ]
    else:
        parser.error("Specify either --batch_dir or (--adapter and --sol).")

    write_verification_csv(rows, args.out_csv)
    n_ok = sum(1 for r in rows if r["ok"])
    if args.out_csv:
        print(f"[Verifier] Checked {len(rows)} solution(s): {n_ok} PASS, {len(rows) - n_ok} FAIL -> {args.out_csv}")
    sys.exit(0 if n_ok == len(rows) else 1)


if __name__ == "__main__":
    main()
