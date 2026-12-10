#!/usr/bin/env python3
# exact_enumerator.py
# Completely SAT/MIP/CP-SAT-independent exact enumerator for small PPDSP instances
# (m <= 10 requests, arbitrary sparse graph E, exact single-visit simple cycles).
#
# Exact Algorithm:
#   For each distinct vehicle type (cap, cost_factor):
#     1) Exact Dijkstra all-pairs shortest paths on sparse graph E using the vehicle's
#        exact rounded arc costs `inst.arc_cost(veh_id, u, v)`.
#     2) Enumerate non-empty request subsets S subseteq R in INCREASING cardinality |S| = 1..m:
#        - Exact strict-subset dominance pruning:
#          Let M(S) = max_{S' subsetneq S} net_profit(type, S'). Because requests are
#          optional and vehicles have independent routes, any route serving S with
#          cost >= profit(S) - M(S) is dominated by serving S' on the same vehicle.
#          Hence we only need simple cycles with cost < profit(S) - M(S).
#        - Phase 1 (Metric-closure Held-Karp DP):
#          Exact backward Held-Karp DP over precedence- and capacity-valid subsets of
#          terminal nodes T_S = {f(r), g(r) : r in S}. If the optimal terminal ordering
#          expands via shortest paths into a vertex-simple cycle in E, it is immediately
#          proven optimal (cost == metric-closure lower bound).
#        - Phase 2a (Greedy vertex-disjoint incumbent):
#          Route each leg of promising metric-closure orderings via Dijkstra avoiding
#          previously visited nodes and future terminals to obtain a tight exact upper
#          bound `incumbent_cost`.
#        - Phase 2b (Exact A* on physical graph E):
#          Search strictly below `incumbent_cost` using Held-Karp DP as an exact admissible
#          heuristic, exact bitmask reachability pruning (without traversing depot as an
#          intermediate node), and direct shortest-path completion via `_dijkstra_avoiding`
#          the instant all terminals T_S are visited (`nt_mask == full_mask`).
#   3) Exact fleet set-partition DP across all |T| vehicles over 0 .. 2^m - 1.
#   4) Self-verifies the final solution via independent_verifier.verify_solution and
#      optionally exports a standardized `.sol.json`.

import argparse
import heapq
import json
import os
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

from independent_verifier import IndependentInstance, verify_solution

INF = 10**15


def _dijkstra_all_pairs(
    inst: IndependentInstance, veh_id: int
) -> Tuple[List[List[int]], List[List[int]], List[List[Tuple[int, int]]], List[int]]:
    """
    Compute exact shortest-path costs, next-hop table, sorted adjacency list, and
    per-node outgoing neighbor bitmasks on sparse graph E using vehicle `veh_id`'s
    exact rounded arc costs `inst.arc_cost(veh_id, u, v)`.
    """
    n = inst.num_nodes
    adj_list: List[List[Tuple[int, int]]] = [[] for _ in range(n)]
    adj_mask: List[int] = [0] * n
    for u in range(n):
        row = inst.adj[u]
        m_u = 0
        nbrs: List[Tuple[int, int]] = []
        for v in range(n):
            if u != v and row[v] != 0:
                nbrs.append((v, inst.arc_cost(veh_id, u, v)))
                m_u |= (1 << v)
        nbrs.sort(key=lambda pair: pair[1])
        adj_list[u] = nbrs
        adj_mask[u] = m_u

    sp_cost = [[INF] * n for _ in range(n)]
    sp_next = [[-1] * n for _ in range(n)]

    for src in range(n):
        dist = sp_cost[src]
        dist[src] = 0
        parent = [-1] * n
        pq: List[Tuple[int, int]] = [(0, src)]
        depot = inst.depot
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist[u]:
                continue
            if u == depot and src != depot:
                continue
            for v, w in adj_list[u]:
                nd = d + w
                if nd < dist[v]:
                    dist[v] = nd
                    parent[v] = u
                    heapq.heappush(pq, (nd, v))
        for dst in range(n):
            if dst == src or dist[dst] >= INF:
                continue
            cur = dst
            while parent[cur] != src and parent[cur] != -1:
                cur = parent[cur]
            if parent[cur] == src:
                sp_next[src][dst] = cur

    return sp_cost, sp_next, adj_list, adj_mask


def _expand_sp_arcs(
    sp_next: Sequence[Sequence[int]], u: int, v: int
) -> Optional[List[Tuple[int, int]]]:
    arcs: List[Tuple[int, int]] = []
    cur = u
    steps = 0
    limit = len(sp_next) + 2
    while cur != v:
        nxt = sp_next[cur][v]
        if nxt < 0 or steps > limit:
            return None
        arcs.append((cur, nxt))
        cur = nxt
        steps += 1
    return arcs


def _dijkstra_avoiding(
    adj_list: Sequence[Sequence[Tuple[int, int]]],
    src: int,
    dst: int,
    forbidden_mask: int,
    cost_limit: int = INF,
) -> Optional[Tuple[int, List[Tuple[int, int]]]]:
    """
    Shortest path from `src` to `dst` in E avoiding all nodes in `forbidden_mask`
    (except `src` and `dst`), pruned strictly below `cost_limit`.
    """
    n = len(adj_list)
    dist = [INF] * n
    parent = [-1] * n
    dist[src] = 0
    pq: List[Tuple[int, int]] = [(0, src)]
    forb = forbidden_mask & ~((1 << src) | (1 << dst))

    while pq:
        d, u = heapq.heappop(pq)
        if d >= cost_limit:
            return None
        if d > dist[u]:
            continue
        if u == dst:
            arcs: List[Tuple[int, int]] = []
            cur = dst
            while cur != src:
                p = parent[cur]
                arcs.append((p, cur))
                cur = p
            arcs.reverse()
            return d, arcs
        for v, w in adj_list[u]:
            if forb & (1 << v):
                continue
            nd = d + w
            if nd < dist[v] and nd < cost_limit:
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd, v))
    return None


def _try_greedy_simple_cycle(
    adj_list: Sequence[Sequence[Tuple[int, int]]],
    seq_nodes: Sequence[int],
    depot: int,
    cost_limit: int,
) -> Optional[Tuple[int, List[Tuple[int, int]]]]:
    """
    Given a valid terminal visit sequence [depot, t_1, ..., t_L, depot], try to
    route each leg via Dijkstra avoiding all previously visited nodes, future
    terminals, and depot (as intermediate node).
    """
    L_seq = len(seq_nodes)
    total_cost = 0
    all_arcs: List[Tuple[int, int]] = []
    visited_mask = 0  # customer nodes already visited

    for i in range(L_seq - 1):
        u = seq_nodes[i]
        v = seq_nodes[i + 1]
        future_mask = 0
        for j in range(i + 2, L_seq - 1):
            future_mask |= (1 << seq_nodes[j])
        forb = visited_mask | future_mask | (1 << depot)
        rem_budget = cost_limit - total_cost
        if rem_budget <= 0:
            return None
        seg = _dijkstra_avoiding(adj_list, u, v, forb, cost_limit=rem_budget)
        if seg is None:
            return None
        c_seg, arcs_seg = seg
        total_cost += c_seg
        for a, b in arcs_seg:
            all_arcs.append((a, b))
            if b != depot:
                if visited_mask & (1 << b):
                    return None
                visited_mask |= (1 << b)

    return total_cost, all_arcs


def _solve_single_vehicle_subset(
    inst: IndependentInstance,
    cap: int,
    sp_cost: Sequence[Sequence[int]],
    sp_next: Sequence[Sequence[int]],
    adj_list: Sequence[Sequence[Tuple[int, int]]],
    adj_mask: Sequence[int],
    req_indices: Sequence[int],
    cost_upper_bound: int,
    a_star_node_limit: int = 5_000_000,
) -> Optional[Tuple[int, List[Tuple[int, int]]]]:
    """
    Find the exact minimum-cost vertex-simple cycle in E starting and ending at `depot`,
    serving all requests in `req_indices` (precedence + capacity <= cap), strictly
    cheaper than `cost_upper_bound`.

    Returns (min_cost, arcs) or None if no simple cycle with cost < cost_upper_bound exists.
    """
    depot = inst.depot
    if cost_upper_bound <= 0:
        return None

    # Quick single-request capacity check
    for r in req_indices:
        _, q_r, pk, dp = inst.requests[r]
        if pk != dp and q_r > cap:
            return None

    # Collect unique terminal nodes T_S
    term_set = set()
    for r in req_indices:
        _, _, pk, dp = inst.requests[r]
        term_set.add(pk)
        term_set.add(dp)
    terms = sorted(term_set)
    L = len(terms)
    term_to_idx = {node: i for i, node in enumerate(terms)}
    full_mask = (1 << L) - 1

    # Check basic reachability from/to depot
    for node in terms:
        if sp_cost[depot][node] >= INF or sp_cost[node][depot] >= INF:
            return None

    # Net load delta at each terminal node (post-service) & precedence bitmasks
    net_delta = [0] * L
    prec_mask = [0] * L
    for r in req_indices:
        _, q_r, pk, dp = inst.requests[r]
        if pk != dp:
            pi = term_to_idx[pk]
            di = term_to_idx[dp]
            net_delta[pi] += q_r
            net_delta[di] -= q_r
            prec_mask[di] |= (1 << pi)

    # Enumerate all precedence- and capacity-valid subsets of T_S via BFS
    valid_masks: Dict[int, int] = {0: 0}
    bfs_order: List[int] = [0]
    head = 0
    while head < len(bfs_order):
        m = bfs_order[head]
        head += 1
        cur_load = valid_masks[m]
        for i in range(L):
            bit = 1 << i
            if m & bit:
                continue
            if (m & prec_mask[i]) != prec_mask[i]:
                continue
            nload = cur_load + net_delta[i]
            if nload < 0 or nload > cap:
                continue
            nm = m | bit
            if nm not in valid_masks:
                valid_masks[nm] = nload
                bfs_order.append(nm)

    if full_mask not in valid_masks:
        return None

    # Precompute valid next terminal indices for every valid mask
    valid_next: Dict[int, List[int]] = {}
    for m in bfs_order:
        nxts = []
        for i in range(L):
            bit = 1 << i
            if not (m & bit) and ((m | bit) in valid_masks):
                nxts.append(i)
        valid_next[m] = nxts

    # Phase 1: Backward Held-Karp DP on metric closure
    dp_rem: Dict[Tuple[int, int], int] = {}
    dp_choice: Dict[Tuple[int, int], int] = {}

    for i in range(L):
        dp_rem[(i, full_mask)] = sp_cost[terms[i]][depot]
        dp_choice[(i, full_mask)] = -1

    for m in reversed(bfs_order):
        if m == full_mask or m == 0:
            continue
        nxts = valid_next[m]
        if not nxts:
            continue
        tmp = m
        while tmp:
            lsb = tmp & -tmp
            u_idx = lsb.bit_length() - 1
            tmp ^= lsb
            u_node = terms[u_idx]
            best_c = INF
            best_v = -1
            for v_idx in nxts:
                nm = m | (1 << v_idx)
                rem_c = dp_rem.get((v_idx, nm), INF)
                if rem_c >= INF:
                    continue
                cand = sp_cost[u_node][terms[v_idx]] + rem_c
                if cand < best_c:
                    best_c = cand
                    best_v = v_idx
            if best_c < INF:
                dp_rem[(u_idx, m)] = best_c
                dp_choice[(u_idx, m)] = best_v

    best_lb = INF
    best_first = -1
    for i in valid_next[0]:
        rem_c = dp_rem.get((i, 1 << i), INF)
        if rem_c >= INF:
            continue
        cand = sp_cost[depot][terms[i]] + rem_c
        if cand < best_lb:
            best_lb = cand
            best_first = i

    if best_lb >= cost_upper_bound or best_first < 0:
        return None

    # Fast path: expand optimal metric-closure terminal sequence and check vertex-simplicity
    seq_nodes = [depot]
    cur_idx = best_first
    cur_m = 1 << cur_idx
    while cur_idx >= 0:
        seq_nodes.append(terms[cur_idx])
        nxt_idx = dp_choice.get((cur_idx, cur_m), -1)
        if nxt_idx < 0:
            break
        cur_m |= (1 << nxt_idx)
        cur_idx = nxt_idx
    seq_nodes.append(depot)

    expanded_arcs: List[Tuple[int, int]] = []
    visited_phys = set()
    is_simple = True
    num_legs = len(seq_nodes) - 1
    for idx_s in range(num_legs):
        seg = _expand_sp_arcs(sp_next, seq_nodes[idx_s], seq_nodes[idx_s + 1])
        if seg is None:
            is_simple = False
            break
        is_last_leg = (idx_s == num_legs - 1)
        for seg_i, (a, b) in enumerate(seg):
            expanded_arcs.append((a, b))
            is_final_arc = is_last_leg and (seg_i == len(seg) - 1)
            if b == depot:
                if not is_final_arc:
                    is_simple = False
                    break
            else:
                if b in visited_phys:
                    is_simple = False
                    break
                visited_phys.add(b)
        if not is_simple:
            break

    if is_simple and cur_m == full_mask:
        return best_lb, expanded_arcs

    # Phase 2a: Greedy vertex-disjoint Dijkstra routing along top metric-closure orderings
    # to obtain a tight exact upper bound `incumbent_cost` before launching A*.
    incumbent_cost = cost_upper_bound
    incumbent_arcs: Optional[List[Tuple[int, int]]] = None

    cand_starts = sorted(
        valid_next[0],
        key=lambda i: sp_cost[depot][terms[i]] + dp_rem.get((i, 1 << i), INF),
    )
    for start_i in cand_starts:
        lb_i = sp_cost[depot][terms[start_i]] + dp_rem.get((start_i, 1 << start_i), INF)
        if lb_i >= incumbent_cost:
            break
        seq_i = [depot]
        ci = start_i
        cm = 1 << ci
        while ci >= 0:
            seq_i.append(terms[ci])
            ni = dp_choice.get((ci, cm), -1)
            if ni < 0:
                break
            cm |= (1 << ni)
            ci = ni
        seq_i.append(depot)
        if cm != full_mask:
            continue
        g_res = _try_greedy_simple_cycle(adj_list, seq_i, depot, cost_limit=incumbent_cost)
        if g_res is not None and g_res[0] < incumbent_cost:
            incumbent_cost, incumbent_arcs = g_res
            if incumbent_cost == best_lb:
                return incumbent_cost, incumbent_arcs

    # Phase 2b: Exact A* search on physical graph E strictly below `incumbent_cost`,
    # with exact bitmask reachability pruning and direct return-leg Dijkstra completion.
    all_nodes_mask = (1 << inst.num_nodes) - 1
    depot_bit = 1 << depot

    rem_phys_mask_cache: Dict[int, int] = {}
    for m in bfs_order:
        rm = depot_bit
        for i in range(L):
            if not (m & (1 << i)):
                rm |= (1 << terms[i])
        rem_phys_mask_cache[m] = rm

    def is_reachable_remaining(cur_node: int, t_mask: int, p_mask: int) -> bool:
        """
        Exact bitmask BFS on unvisited customer nodes (depot treated strictly as a sink,
        never expanded as an intermediate transit vertex): verifies that `cur_node` can
        reach every unvisited terminal AND `depot` without revisiting `p_mask`.
        """
        req_mask = rem_phys_mask_cache[t_mask]
        avail_expand = (all_nodes_mask ^ p_mask) & ~depot_bit
        reach = 1 << cur_node
        frontier = reach
        while frontier:
            if (reach & req_mask) == req_mask:
                return True
            nf = 0
            tmp = frontier
            while tmp:
                b = tmp & -tmp
                u = b.bit_length() - 1
                tmp ^= b
                nf |= adj_mask[u]
            # Record newly reached nodes (including depot as sink), but only expand non-depot
            newly_reached = nf & ((avail_expand | depot_bit) & ~reach)
            reach |= newly_reached
            frontier = newly_reached & avail_expand
        return (reach & req_mask) == req_mask

    h_cache: Dict[Tuple[int, int], int] = {}

    def compute_h(node: int, t_mask: int) -> int:
        if t_mask == full_mask:
            return sp_cost[node][depot]
        key = (node, t_mask)
        val = h_cache.get(key)
        if val is not None:
            return val
        ti = term_to_idx.get(node)
        if ti is not None and (t_mask & (1 << ti)):
            val = dp_rem.get((ti, t_mask), INF)
        else:
            best_h = INF
            for v_idx in valid_next.get(t_mask, ()):
                rem_c = dp_rem.get((v_idx, t_mask | (1 << v_idx)), INF)
                if rem_c >= INF:
                    continue
                cand = sp_cost[node][terms[v_idx]] + rem_c
                if cand < best_h:
                    best_h = cand
            val = best_h
        h_cache[key] = val
        return val

    def reconstruct_prefix(st: Tuple[int, int, int]) -> List[Tuple[int, int]]:
        rev: List[Tuple[int, int]] = []
        s = st
        while s != start_state:
            ps = parent_map[s]
            rev.append((ps[0], s[0]))
            s = ps
        rev.reverse()
        return rev

    start_state = (depot, 0, 0)
    best_g: Dict[Tuple[int, int, int], int] = {start_state: 0}
    parent_map: Dict[Tuple[int, int, int], Tuple[int, int, int]] = {}
    pq: List[Tuple[int, int, int, int, int]] = [(best_lb, 0, depot, 0, 0)]
    expansions = 0

    while pq:
        f, g, cur, t_mask, p_mask = heapq.heappop(pq)
        if f >= incumbent_cost:
            break
        state = (cur, t_mask, p_mask)
        if g > best_g.get(state, INF):
            continue

        expansions += 1
        if expansions > a_star_node_limit:
            raise RuntimeError(
                f"A* expansion limit ({a_star_node_limit}) exceeded on subset {req_indices} "
                f"(lb={best_lb}, ub={incumbent_cost})"
            )

        for nxt, w in adj_list[cur]:
            ng = g + w
            if ng >= incumbent_cost:
                continue
            if nxt == depot:
                # Depot return is handled directly when full_mask is reached below
                continue

            pbit = 1 << nxt
            if p_mask & pbit:
                continue

            nt_mask = t_mask
            ti = term_to_idx.get(nxt)
            if ti is not None:
                if (t_mask & prec_mask[ti]) != prec_mask[ti]:
                    continue
                nt_mask = t_mask | (1 << ti)
                if nt_mask not in valid_masks:
                    continue

            np_mask = p_mask | pbit

            # Direct exact return-leg completion once all terminals T_S are visited!
            if nt_mask == full_mask:
                rem_budget = incumbent_cost - ng
                if rem_budget <= 0:
                    continue
                ret_seg = _dijkstra_avoiding(
                    adj_list, nxt, depot, np_mask, cost_limit=rem_budget
                )
                if ret_seg is not None:
                    ret_c, ret_arcs = ret_seg
                    tot_c = ng + ret_c
                    if tot_c < incumbent_cost:
                        incumbent_cost = tot_c
                        incumbent_arcs = reconstruct_prefix(state) + [(cur, nxt)] + ret_arcs
                continue

            h_val = compute_h(nxt, nt_mask)
            if h_val >= INF:
                continue
            nf = ng + h_val
            if nf >= incumbent_cost:
                continue
            if not is_reachable_remaining(nxt, nt_mask, np_mask):
                continue

            nstate = (nxt, nt_mask, np_mask)
            if ng < best_g.get(nstate, INF):
                best_g[nstate] = ng
                parent_map[nstate] = state
                heapq.heappush(pq, (nf, ng, nxt, nt_mask, np_mask))

    if incumbent_arcs is not None:
        return incumbent_cost, incumbent_arcs
    return None


def solve_exact_enumeration(
    inst: IndependentInstance,
    max_requests_guard: int = 12,
) -> dict:
    """
    Solve PPDSP to proven global optimality by exact subset enumeration +
    single-vehicle simple-cycle DP/A* + multi-vehicle set-partition DP.
    """
    t0 = time.monotonic()
    m = inst.num_reqs
    T = inst.num_vehs
    if m > max_requests_guard:
        raise ValueError(
            f"exact_enumerator is intended for small instances (m <= {max_requests_guard}); got m={m}."
        )

    # Order subsets 1 .. (1<<m)-1 by increasing popcount for exact strict-subset dominance pruning
    masks_by_size = sorted(range(1, 1 << m), key=lambda x: (x.bit_count(), x))

    type_cache: Dict[Tuple[int, float], Tuple[Dict[int, int], Dict[int, List[Tuple[int, int]]]]] = {}
    veh_type_keys: List[Tuple[int, float]] = []

    for t in range(T):
        cap, cfac = inst.vehicles[t]
        tkey = (cap, round(cfac, 8))
        veh_type_keys.append(tkey)
        if tkey in type_cache:
            continue

        sp_cost, sp_next, adj_list, adj_mask = _dijkstra_all_pairs(inst, t)
        best_profit_for_sub: Dict[int, int] = {}
        best_arcs_for_sub: Dict[int, List[Tuple[int, int]]] = {}
        # best_dom[mask] = max net profit achievable by serving ANY subset S' subseteq mask on 1 vehicle
        best_dom: List[int] = [0] * (1 << m)

        for mask in masks_by_size:
            m_strict = 0
            tmp = mask
            while tmp:
                b = tmp & -tmp
                prev = best_dom[mask ^ b]
                if prev > m_strict:
                    m_strict = prev
                tmp ^= b

            reqs_in_sub = [r for r in range(m) if (mask >> r) & 1]
            profit_s = sum(inst.requests[r][0] for r in reqs_in_sub)
            cost_ub = profit_s - m_strict  # must achieve cost < cost_ub to strictly beat best strict subset

            best_dom[mask] = m_strict
            if cost_ub <= 0:
                continue

            res = _solve_single_vehicle_subset(
                inst=inst,
                cap=cap,
                sp_cost=sp_cost,
                sp_next=sp_next,
                adj_list=adj_list,
                adj_mask=adj_mask,
                req_indices=reqs_in_sub,
                cost_upper_bound=cost_ub,
            )
            if res is not None:
                min_cost, arcs = res
                net_profit = profit_s - min_cost
                if net_profit > m_strict:
                    best_profit_for_sub[mask] = net_profit
                    best_arcs_for_sub[mask] = arcs
                    best_dom[mask] = net_profit

        type_cache[tkey] = (best_profit_for_sub, best_arcs_for_sub)

    # Exact fleet set-partition DP across vehicles 0 .. T-1
    dp_prev: Dict[int, int] = {0: 0}
    choice_per_veh: List[Dict[int, Tuple[int, int]]] = []

    for t in range(T):
        prof_map, _ = type_cache[veh_type_keys[t]]
        dp_cur: Dict[int, int] = dict(dp_prev)
        ch_cur: Dict[int, Tuple[int, int]] = {pm: (pm, 0) for pm in dp_prev}

        for sub, sub_prof in prof_map.items():
            for pm, pv in dp_prev.items():
                if pm & sub:
                    continue
                nm = pm | sub
                cand = pv + sub_prof
                if cand > dp_cur.get(nm, -1):
                    dp_cur[nm] = cand
                    ch_cur[nm] = (pm, sub)

        dp_prev = dp_cur
        choice_per_veh.append(ch_cur)

    best_total_mask = max(dp_prev.keys(), key=lambda mk: dp_prev[mk])
    best_obj = dp_prev[best_total_mask]

    vehicles_sol: Dict[int, Dict[str, List]] = {
        t: {"arcs": [], "requests": []} for t in range(T)
    }
    cur_mask = best_total_mask
    for t in range(T - 1, -1, -1):
        pm, sub = choice_per_veh[t][cur_mask]
        if sub != 0:
            _, arcs_map = type_cache[veh_type_keys[t]]
            vehicles_sol[t]["arcs"] = list(arcs_map[sub])
            vehicles_sol[t]["requests"] = [r for r in range(m) if (sub >> r) & 1]
        cur_mask = pm

    wall_sec = time.monotonic() - t0

    ok, recomp_obj, viols = verify_solution(inst, vehicles_sol, reported_obj=best_obj)
    if not ok:
        raise AssertionError(
            f"Internal verifier failure in exact_enumerator on {inst.pdp_name}: {viols}"
        )

    return {
        "instance": inst.pdp_name,
        "reqs": m,
        "vehs": T,
        "k": inst.k,
        "method": "exact_enum",
        "has_solution": True,
        "optimal": True,
        "reported_obj": int(best_obj),
        "recomputed_obj": int(recomp_obj),
        "wall_sec": wall_sec,
        "vehicles": [
            {
                "id": t,
                "arcs": [[int(u), int(v)] for (u, v) in vehicles_sol[t]["arcs"]],
                "requests": list(vehicles_sol[t]["requests"]),
            }
            for t in range(T)
        ],
    }


def main():
    parser = argparse.ArgumentParser(
        description="Independent Exact Enumerator for Small PPDSP Instances"
    )
    parser.add_argument("instance", type=str, help="Benchmark name without extension (e.g., P-n19-k2)")
    parser.add_argument("--k", type=int, default=3, help="k-NN parameter (default: 3)")
    parser.add_argument("--csv_dir", type=str, default=".", help="Directory containing the 4 instance CSVs")
    parser.add_argument("--reqs", type=int, default=None, help="Explicit request count")
    parser.add_argument("--vehs", type=int, default=None, help="Explicit vehicle count")
    parser.add_argument("--dump_json", type=str, default=None, help="Optional path to save .sol.json")
    args = parser.parse_args()

    inst = IndependentInstance(
        pdp_name=args.instance.replace(".vrp", ""),
        k=args.k,
        csv_dir=args.csv_dir,
        num_reqs=args.reqs,
        num_vehs=args.vehs,
    )
    res = solve_exact_enumeration(inst)
    if args.dump_json:
        with open(args.dump_json, "w", encoding="utf-8") as f:
            json.dump(res, f, indent=2)
    print(
        f"[ExactEnum] {res['instance']} r={res['reqs']} v={res['vehs']} k={res['k']} "
        f"| OPT={res['reported_obj']} | wall={res['wall_sec']:.3f}s | verified=OK"
    )


if __name__ == "__main__":
    main()
