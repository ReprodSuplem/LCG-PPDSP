# ppdsp_cegar_py.py
# Pure-Python 1:1 replication of PPDSP_utils.cc capacity verification,
# Minimal Conflict Set (MCS) extraction, homogeneous-fleet cut broadcasting,
# and structural path / order cut generation (Eqs. (22)-(23)).

from typing import Dict, List, Optional, Sequence, Tuple
from ppdsp_utils import PPDSP_utils


def get_homogeneous_vehicle_groups(vehicle_list: Sequence[Sequence]) -> List[List[int]]:
    """
    Build per-vehicle homogeneous symmetry group lookup table identical to
    PPDSP_utils.cc `identicalVehicles` (derived from PPDSP_utils.get_sbc_groups).
    """
    n_veh = len(vehicle_list)
    identical = [[t] for t in range(n_veh)]
    groups = PPDSP_utils.get_sbc_groups(vehicle_list)
    for _, members in groups.items():
        members_list = list(members)
        for v in members_list:
            identical[v] = members_list
    return identical


def compute_total_revenue(inst) -> int:
    """Return W_rev = sum_{r in R} p_r."""
    return sum(int(req[0]) for req in inst.requestList)


def compute_model_penalty(inst, filtered_xy_model: Sequence[int], total_revenue: Optional[int] = None) -> Tuple[int, int, int, int]:
    """
    Compute (penalty, obj, collected_profit, routing_cost) directly from a
    decoded/filtered positive x/y model, matching ppdsp_maxsat.py soft clauses
    and PPDSP_utils.evaluateSolution.

    Identity: penalty = W_rev - obj = (W_rev - collected_profit) + routing_cost.
    """
    if inst.id2Var is None:
        PPDSP_utils.buildVarIndexMap(inst)
    if total_revenue is None:
        total_revenue = compute_total_revenue(inst)

    routing_cost = 0
    collected_profit = 0
    for vid in filtered_xy_model:
        var_info = inst.id2Var.get(vid)
        if var_info is None:
            continue
        if var_info[0] == 'x':
            _, t, o, d = var_info
            if o != d:
                routing_cost += inst.my_round_int(inst.vehicleList[t][1] * inst.locaList[o][d])
        elif var_info[0] == 'y':
            _, r, _ = var_info
            collected_profit += int(inst.requestList[r][0])

    obj = collected_profit - routing_cost
    penalty = total_revenue - obj
    return penalty, obj, collected_profit, routing_cost


def decode_xy_model(inst, xy_model: Sequence[int]) -> Tuple[List[List[Tuple[int, int]]], List[List[int]]]:
    """
    Reconstruct ordered vehicle routes R^t and assigned request lists S_t from
    positive x/y literal IDs. Replicates PPDSP_utils::decodeModel strictly,
    including subtour / depot-return / orphan-request sanity assertions.
    """
    if inst.id2Var is None:
        PPDSP_utils.buildVarIndexMap(inst)

    n_veh = inst.lenOfVehicle
    depot = inst.lenOfLocation
    raw_edges: List[List[Tuple[int, int]]] = [[] for _ in range(n_veh)]
    veh_reqs: List[List[int]] = [[] for _ in range(n_veh)]

    for vid in xy_model:
        info = inst.id2Var.get(vid)
        if info is None:
            continue
        if info[0] == 'x':
            _, t, o, d = info
            if o != d:
                raw_edges[t].append((o, d))
        elif info[0] == 'y':
            _, r, t = info
            veh_reqs[t].append(r)

    veh_routes: List[List[Tuple[int, int]]] = [[] for _ in range(n_veh)]
    for t in range(n_veh):
        veh_reqs[t].sort()
        edges = raw_edges[t]
        if not edges:
            if veh_reqs[t]:
                raise RuntimeError(
                    f"[PPDSP-CEGAR Error] Vehicle {t} has assigned requests {veh_reqs[t]} "
                    f"but no active routing edges in decode_xy_model."
                )
            continue

        nxt: Dict[int, int] = {}
        for o, d in edges:
            if o in nxt:
                raise RuntimeError(
                    f"[PPDSP-CEGAR Error] Out-degree > 1 at node {o} on vehicle {t}."
                )
            nxt[o] = d

        route: List[Tuple[int, int]] = []
        cur = depot
        visited_steps = 0
        while cur in nxt and visited_steps <= len(edges):
            d = nxt[cur]
            route.append((cur, d))
            cur = d
            visited_steps += 1
            if cur == depot:
                break

        if len(route) != len(edges):
            raise RuntimeError(
                f"[PPDSP-CEGAR Error] Disconnected subtour or degree violation on vehicle {t} "
                f"(route size {len(route)} vs active edges {len(edges)})."
            )
        if not route or route[-1][1] != depot:
            raise RuntimeError(
                f"[PPDSP-CEGAR Error] Route on vehicle {t} does not return to depot ({depot})."
            )
        veh_routes[t] = route

    return veh_routes, veh_reqs


def check_overload_vehicle(
    inst,
    veh_id: int,
    route: Sequence[Tuple[int, int]],
    assigned_reqs: Sequence[int],
    cut_type: str = "order",
    enable_broadcast: bool = True,
    identical_vehicles: Optional[Sequence[Sequence[int]]] = None,
) -> Tuple[bool, List[List[int]]]:
    """
    1:1 Python replication of PPDSP_utils::checkOverload (Algorithm 1,
    Proposition 1, Eq. (22) path cut, Eq. (23) order cut).

    Returns:
        (violated: bool, learnt_clauses: List[List[int]])
        Each clause is a sorted, deduplicated list of signed DIMACS literals.
    """
    if not route:
        if assigned_reqs:
            raise RuntimeError(
                f"[PPDSP-CEGAR Error] Vehicle {veh_id} has assigned requests but an empty route."
            )
        return False, []

    capacity = int(inst.vehicleList[veh_id][0])
    load = 0
    n_req = inst.lenOfRequest
    onboard = [False] * n_req

    req_list = inst.requestList

    for k, (_, d) in enumerate(route):
        for r in assigned_reqs:
            q_r = int(req_list[r][1])
            pk = int(req_list[r][2])
            dp = int(req_list[r][3])
            if d == pk and d == dp:
                continue
            elif d == pk:
                load += q_r
                onboard[r] = True
            elif d == dp and onboard[r]:
                load -= q_r
                onboard[r] = False

        if load > capacity:
            # 1. Collect active onboard requests
            onboard_reqs = [r for r in assigned_reqs if onboard[r]]

            # 2. Sort descending by demand q_r (stable sort -> deterministic tie-breaking by r)
            onboard_reqs.sort(key=lambda r: -int(req_list[r][1]))

            # 3. Greedily build Minimal Conflict Set (MCS) until subset load > capacity
            minimal_conflict: List[int] = []
            subset_load = 0
            for r in onboard_reqs:
                subset_load += int(req_list[r][1])
                minimal_conflict.append(r)
                if subset_load > capacity:
                    break

            # 4. Determine homogeneous broadcast targets
            if enable_broadcast:
                if identical_vehicles is None:
                    identical_vehicles = get_homogeneous_vehicle_groups(inst.vehicleList)
                target_vehicles = identical_vehicles[veh_id]
            else:
                target_vehicles = [veh_id]

            learnt_clauses: List[List[int]] = []
            cut_type_norm = cut_type.lower()

            if cut_type_norm == "path":
                # Eq. (22): (bigvee_{r in S_conflict} ~y^t_r) vee (bigvee_{(i,j) in E_prefix} ~x^t_{ij})
                for target_id in target_vehicles:
                    lits = []
                    for r in minimal_conflict:
                        vid = inst.yVarList[r][target_id]
                        if vid != 0:
                            lits.append(-vid)
                    for step in range(k + 1):
                        src, tgt = route[step]
                        x_vid = inst.xVarList[target_id][src][tgt]
                        if x_vid != 0:
                            lits.append(-x_vid)
                    clause = sorted(set(lits))
                    # Defensive tautology check (never happens for valid MCS, but safe)
                    lit_set = set(clause)
                    if any(-l in lit_set for l in clause):
                        continue
                    learnt_clauses.append(clause)

            elif cut_type_norm == "order":
                # Eq. (23): bigvee_{r in S_conflict} (~y^t_r vee ~nu^t_{f(r),eps} vee nu^t_{g(r),eps})
                # for all target_id and eps in {0, ..., lenOfLocation - 2}
                max_p = inst.lenOfLocation - 1
                for target_id in target_vehicles:
                    for p in range(max_p):
                        lits = []
                        for r in minimal_conflict:
                            vid = inst.yVarList[r][target_id]
                            if vid != 0:
                                lits.append(-vid)
                        for r in minimal_conflict:
                            pk = int(req_list[r][2])
                            nu_vid = inst.nuVarList[target_id][pk][p]
                            if nu_vid != 0:
                                lits.append(-nu_vid)
                        for r in minimal_conflict:
                            dp = int(req_list[r][3])
                            nu_vid = inst.nuVarList[target_id][dp][p]
                            if nu_vid != 0:
                                lits.append(nu_vid)
                        clause = sorted(set(lits))
                        lit_set = set(clause)
                        if any(-l in lit_set for l in clause):
                            continue
                        learnt_clauses.append(clause)
            else:
                raise ValueError(f"Unsupported cut_type: {cut_type!r} (expected 'path' or 'order')")

            return True, learnt_clauses

    return False, []


def check_and_generate_cuts(
    inst,
    full_model: Sequence[int],
    cut_type: str = "order",
    enable_broadcast: bool = True,
    identical_vehicles: Optional[Sequence[Sequence[int]]] = None,
) -> Tuple[bool, List[List[int]], List[int]]:
    """
    Check all vehicles for capacity overload on a candidate truth assignment.
    Returns:
        (violated, all_learnt_clauses, filtered_xy_model)
    """
    xy_model = PPDSP_utils.extractXYModel(inst, full_model)
    veh_routes, veh_reqs = decode_xy_model(inst, xy_model)

    if identical_vehicles is None:
        identical_vehicles = get_homogeneous_vehicle_groups(inst.vehicleList)

    violated = False
    all_cuts: List[List[int]] = []
    for t in range(inst.lenOfVehicle):
        v_ov, clauses = check_overload_vehicle(
            inst=inst,
            veh_id=t,
            route=veh_routes[t],
            assigned_reqs=veh_reqs[t],
            cut_type=cut_type,
            enable_broadcast=enable_broadcast,
            identical_vehicles=identical_vehicles,
        )
        if v_ov:
            violated = True
            all_cuts.extend(clauses)

    return violated, all_cuts, xy_model
