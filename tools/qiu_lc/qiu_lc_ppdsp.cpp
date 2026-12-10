// qiu_lc_ppdsp.cpp
// Exact Location-Consistent (Qiu-LC) & Original Relaxed (Qiu-Orig) C++17 Solver
// adapting Qiu, Feuerriegel, & Neumann (2017), EJOR 259(1), 155-169 (Alg. GRAPHSEARCH)
// to our sparse location-based PPDSP benchmark format.
//
// Alignment with our MIP model Eqs. (1)-(9) in `--mode lc_exact`:
//   - Sparse directed graph E from `adjMatrx{k}_*.csv` (arcs strictly in E).
//   - Exact rounded arc costs `my_round_int(cost_factor * dist_fw[u][v])` matching
//     `ppdsp_ins_gen.py` and `independent_verifier.py`.
//   - No time windows and no 56-hour total trip duration limit.
//   - Identical fleet size |T|, vehicle capacities c_t, and request revenues p_r.
//   - Strict single physical vertex visit per vehicle (vertex-simple depot-to-depot
//     cycles; all co-located pickups/deliveries on a vehicle occur at the single visit).
//   - Exact terminal-sequence branch-and-bound with metric-closure lower bounds
//     (depot-free shortest paths), exact 128-bit bitmask A* simple-cycle resolution
//     when shortest paths collide on physical vertices, wall-clock timeout, anytime
//     incumbents, sound dual upper bound tracking, and T1 `.sol.json` export.
//
// Also provides `--mode orig_relaxed` (original Qiu request-based GRAPHSEARCH on the
// metric closure allowing physical vertex revisits) for quantitative relaxation gap
// comparison.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

using namespace std;

static constexpr long long INF_COST = (1LL << 58);
static constexpr int MAX_NODES = 128;

// Exact integer rounding matching ppdsp_ins_gen.py / independent_verifier.py
static inline long long my_round_int(double x) {
    return static_cast<long long>(std::floor((x * 2.0 + 1.0) / 2.0));
}

// Lightweight 128-bit bitset supporting up to 128 physical vertices (covers P-n101-k4)
struct Mask128 {
    uint64_t lo = 0;
    uint64_t hi = 0;

    inline void set(int b) {
        if (b < 64) lo |= (1ULL << b);
        else hi |= (1ULL << (b - 64));
    }
    inline void reset(int b) {
        if (b < 64) lo &= ~(1ULL << b);
        else hi &= ~(1ULL << (b - 64));
    }
    inline bool test(int b) const {
        if (b < 64) return (lo >> b) & 1ULL;
        return (hi >> (b - 64)) & 1ULL;
    }
    inline Mask128 operator|(const Mask128& o) const { return {lo | o.lo, hi | o.hi}; }
    inline Mask128 operator&(const Mask128& o) const { return {lo & o.lo, hi & o.hi}; }
    inline Mask128 operator~() const { return {~lo, ~hi}; }
    inline bool any() const { return (lo | hi) != 0ULL; }
    inline bool operator==(const Mask128& o) const { return lo == o.lo && hi == o.hi; }
};

struct Request {
    int id = 0;
    long long rev = 0;
    long long dem = 0;
    int pk = 0;
    int dp = 0;
};

struct Vehicle {
    int id = 0;
    long long cap = 0;
    double cost_fac = 1.0;
};

struct Edge {
    int to;
    long long w;
};

struct Instance {
    string name;
    int num_nodes = 0;
    int depot = 0;
    int num_reqs = 0;
    int num_vehs = 0;
    int knn = 3;
    bool all_homogeneous = true;

    vector<pair<double, double>> coords;
    vector<vector<int>> adj;
    vector<vector<long long>> dist_fw;  // Floyd-Warshall distance matrix (matches ppdsp_ins_gen.py)
    vector<vector<int>> next_hop_fw;    // Next-hop table for orig_relaxed physical projection
    vector<Request> reqs;
    vector<Vehicle> vehs;

    // Per-vehicle-type sparse graph data (grouped by unique (cap, cost_fac))
    vector<int> veh_type_id;
    vector<vector<vector<Edge>>> type_adj;          // [type][u] -> outgoing edges (v, exact_arc_cost)
    vector<vector<Mask128>> type_adj_mask;          // [type][u] -> neighbor bitmask
    vector<vector<vector<long long>>> type_sp_cost; // [type][u][v] -> shortest path in E avoiding intermediate depot
    vector<vector<vector<int>>> type_sp_next;       // [type][u][v] -> first hop on depot-free shortest path

    static vector<string> split_csv(const string& line) {
        vector<string> out;
        string tok;
        stringstream ss(line);
        while (getline(ss, tok, ',')) {
            size_t b = tok.find_first_not_of(" \t\r\n");
            size_t e = tok.find_last_not_of(" \t\r\n");
            if (b == string::npos) out.push_back("");
            else out.push_back(tok.substr(b, e - b + 1));
        }
        return out;
    }

    bool load(const string& dir, const string& inst_name, int req_cnt, int veh_cnt, int k_val) {
        name = inst_name;
        num_reqs = req_cnt;
        num_vehs = veh_cnt;
        knn = k_val;

        // 1. Load vehicleInfo{V}_{name}.csv (auto-skip header if non-numeric)
        {
            string fpath = dir + "/vehicleInfo" + to_string(veh_cnt) + "_" + inst_name + ".csv";
            ifstream fin(fpath);
            if (!fin) { cerr << "[Error] Cannot open " << fpath << "\n"; return false; }
            string line;
            bool first_line = true;
            int vid = 0;
            while (getline(fin, line)) {
                if (line.find_first_not_of(" \t\r\n") == string::npos) continue;
                auto cols = split_csv(line);
                if (cols.size() < 3) continue;
                if (first_line) {
                    first_line = false;
                    try {
                        (void)stod(cols[1]);
                    } catch (...) {
                        continue; // skip header row
                    }
                }
                Vehicle v;
                v.id = vid++;
                v.cap = my_round_int(stod(cols[1]));
                v.cost_fac = stod(cols[2]);
                vehs.push_back(v);
            }
            num_vehs = static_cast<int>(vehs.size());
        }

        // Check homogeneity
        all_homogeneous = true;
        for (int t = 1; t < num_vehs; ++t) {
            if (vehs[t].cap != vehs[0].cap || std::fabs(vehs[t].cost_fac - vehs[0].cost_fac) > 1e-9) {
                all_homogeneous = false;
                break;
            }
        }

        // 2. Load 2DNode_{name}.csv
        {
            string fpath = dir + "/2DNode_" + inst_name + ".csv";
            ifstream fin(fpath);
            if (!fin) { cerr << "[Error] Cannot open " << fpath << "\n"; return false; }
            string line;
            while (getline(fin, line)) {
                if (line.find_first_not_of(" \t\r\n") == string::npos) continue;
                auto cols = split_csv(line);
                if (cols.size() < 2) continue;
                coords.push_back({stod(cols[0]), stod(cols[1])});
            }
            num_nodes = static_cast<int>(coords.size());
            if (num_nodes > MAX_NODES) {
                cerr << "[Error] num_nodes=" << num_nodes << " exceeds MAX_NODES=" << MAX_NODES << "\n";
                return false;
            }
            depot = num_nodes - 1;
        }

        // 3. Load adjMatrx{knn}_{name}.csv
        {
            string fpath = dir + "/adjMatrx" + to_string(knn) + "_" + inst_name + ".csv";
            ifstream fin(fpath);
            if (!fin) { cerr << "[Error] Cannot open " << fpath << "\n"; return false; }
            string line;
            while (getline(fin, line)) {
                if (line.find_first_not_of(" \t\r\n") == string::npos) continue;
                auto cols = split_csv(line);
                vector<int> row;
                row.reserve(cols.size());
                for (const auto& s : cols) {
                    if (!s.empty()) row.push_back(static_cast<int>(my_round_int(stod(s))));
                }
                adj.push_back(std::move(row));
            }
            if (static_cast<int>(adj.size()) != num_nodes) {
                cerr << "[Error] Adjacency matrix row count mismatch\n";
                return false;
            }
        }

        // 4. Floyd-Warshall matrix (exact match with ppdsp_ins_gen.py & independent_verifier.py)
        const long long INF_D = 999999LL;
        dist_fw.assign(num_nodes, vector<long long>(num_nodes, INF_D));
        next_hop_fw.assign(num_nodes, vector<int>(num_nodes, -1));
        for (int i = 0; i < num_nodes; ++i) {
            for (int j = 0; j < num_nodes; ++j) {
                if (adj[i][j] == 0) {
                    dist_fw[i][j] = (i == j) ? 0 : INF_D;
                    if (i == j) next_hop_fw[i][j] = j;
                } else if (adj[i][j] == 2) {
                    dist_fw[i][j] = 0;
                    next_hop_fw[i][j] = j;
                } else if (adj[i][j] == 1) {
                    double dx = coords[i].first - coords[j].first;
                    double dy = coords[i].second - coords[j].second;
                    dist_fw[i][j] = my_round_int(std::hypot(dx, dy));
                    next_hop_fw[i][j] = j;
                }
            }
        }
        for (int mid = 0; mid < num_nodes; ++mid) {
            for (int i = 0; i < num_nodes; ++i) {
                if (dist_fw[i][mid] >= INF_D) continue;
                for (int j = 0; j < num_nodes; ++j) {
                    if (dist_fw[mid][j] >= INF_D) continue;
                    long long cand = dist_fw[i][mid] + dist_fw[mid][j];
                    if (cand < dist_fw[i][j]) {
                        dist_fw[i][j] = cand;
                        next_hop_fw[i][j] = next_hop_fw[i][mid];
                    }
                }
            }
        }

        // 5. Load requestInfo{R}_{name}.csv
        {
            string fpath = dir + "/requestInfo" + to_string(req_cnt) + "_" + inst_name + ".csv";
            ifstream fin(fpath);
            if (!fin) { cerr << "[Error] Cannot open " << fpath << "\n"; return false; }
            string line;
            int rid = 0;
            while (getline(fin, line)) {
                if (line.find_first_not_of(" \t\r\n") == string::npos) continue;
                auto cols = split_csv(line);
                if (cols.size() < 4) continue;
                Request r;
                r.id = rid++;
                r.rev = my_round_int(stod(cols[0]));
                r.dem = my_round_int(stod(cols[1]));
                r.pk = static_cast<int>(my_round_int(stod(cols[2])));
                r.dp = static_cast<int>(my_round_int(stod(cols[3])));
                reqs.push_back(r);
            }
            num_reqs = static_cast<int>(reqs.size());
        }

        // 6. Precompute per-vehicle-type sparse adjacency lists & depot-free shortest paths
        build_vehicle_type_graphs();
        return true;
    }

    inline long long arc_cost_fw(int t, int u, int v) const {
        if (u == v) return 0;
        return my_round_int(vehs[t].cost_fac * static_cast<double>(dist_fw[u][v]));
    }

    void build_vehicle_type_graphs() {
        veh_type_id.assign(num_vehs, -1);
        vector<pair<long long, double>> types;
        for (int t = 0; t < num_vehs; ++t) {
            int found = -1;
            for (int tid = 0; tid < static_cast<int>(types.size()); ++tid) {
                if (types[tid].first == vehs[t].cap &&
                    std::fabs(types[tid].second - vehs[t].cost_fac) < 1e-9) {
                    found = tid;
                    break;
                }
            }
            if (found < 0) {
                found = static_cast<int>(types.size());
                types.push_back({vehs[t].cap, vehs[t].cost_fac});
                // Build sparse adjacency list + depot-free all-pairs Dijkstra for this type
                vector<vector<Edge>> adj_l(num_nodes);
                vector<Mask128> adj_m(num_nodes);
                for (int u = 0; u < num_nodes; ++u) {
                    for (int v = 0; v < num_nodes; ++v) {
                        if (u != v && adj[u][v] != 0) {
                            long long w = my_round_int(vehs[t].cost_fac * static_cast<double>(dist_fw[u][v]));
                            adj_l[u].push_back({v, w});
                            adj_m[u].set(v);
                        }
                    }
                    sort(adj_l[u].begin(), adj_l[u].end(),
                         [](const Edge& a, const Edge& b) { return a.w < b.w; });
                }

                vector<vector<long long>> sp_c(num_nodes, vector<long long>(num_nodes, INF_COST));
                vector<vector<int>> sp_n(num_nodes, vector<int>(num_nodes, -1));

                for (int src = 0; src < num_nodes; ++src) {
                    auto& d = sp_c[src];
                    vector<int> par(num_nodes, -1);
                    d[src] = 0;
                    using PQItem = pair<long long, int>;
                    priority_queue<PQItem, vector<PQItem>, greater<PQItem>> pq;
                    pq.push({0, src});
                    while (!pq.empty()) {
                        auto [du, u] = pq.top();
                        pq.pop();
                        if (du > d[u]) continue;
                        // Never expand outgoing edges from depot when src != depot
                        // (depot cannot serve as an intermediate transit vertex in any simple cycle)
                        if (u == depot && src != depot) continue;
                        for (const auto& e : adj_l[u]) {
                            long long nd = du + e.w;
                            if (nd < d[e.to]) {
                                d[e.to] = nd;
                                par[e.to] = u;
                                pq.push({nd, e.to});
                            }
                        }
                    }
                    for (int dst = 0; dst < num_nodes; ++dst) {
                        if (dst == src || d[dst] >= INF_COST) continue;
                        int cur = dst;
                        while (par[cur] != src && par[cur] != -1) cur = par[cur];
                        if (par[cur] == src) sp_n[src][dst] = cur;
                    }
                }
                type_adj.push_back(std::move(adj_l));
                type_adj_mask.push_back(std::move(adj_m));
                type_sp_cost.push_back(std::move(sp_c));
                type_sp_next.push_back(std::move(sp_n));
            }
            veh_type_id[t] = found;
        }
    }

    // Expand shortest path on original Floyd-Warshall next_hop table (for orig_relaxed reporting)
    vector<pair<int, int>> expand_fw_sp(int u, int v) const {
        vector<pair<int, int>> edges;
        if (u == v || next_hop_fw[u][v] == -1) return edges;
        int cur = u;
        int guard = 0;
        while (cur != v && guard <= num_nodes + 1) {
            int nxt = next_hop_fw[cur][v];
            if (nxt == -1) break;
            edges.push_back({cur, nxt});
            cur = nxt;
            guard++;
        }
        return edges;
    }
};

struct Timer {
    chrono::steady_clock::time_point t0;
    double limit_sec = 3600.0;
    bool timed_out = false;
    uint64_t check_counter = 0;

    void start(double lim) {
        t0 = chrono::steady_clock::now();
        limit_sec = lim;
        timed_out = false;
        check_counter = 0;
    }

    double elapsed() const {
        return chrono::duration<double>(chrono::steady_clock::now() - t0).count();
    }

    inline bool is_timeout() {
        if (timed_out) return true;
        if ((++check_counter & 1023ULL) == 0ULL) {
            if (elapsed() >= limit_sec) {
                timed_out = true;
                return true;
            }
        }
        return false;
    }
};

struct VehPlan {
    vector<pair<int, int>> arcs;
    vector<int> reqs;
    long long rev = 0;
    long long cost = 0;
    long long profit = 0;
};

struct FleetPlan {
    vector<VehPlan> vehs;
    long long total_profit = 0;
    double best_time_sec = 0.0;
};

// ============================================================================
// Exact Ordered Simple-Cycle Solver for Qiu-LC (handles physical collisions)
// ============================================================================
// Given a vehicle type `tid` and an ordered terminal sequence
//   seq = [depot, v_1, v_2, ..., v_q, depot]
// with all v_1..v_q distinct customer vertices, finds the EXACT minimum-cost
// vertex-simple cycle in sparse graph E visiting v_1..v_q in that exact order
// (without revisiting any vertex or passing through depot intermediately),
// strictly cheaper than `cost_limit`.
//
// Fast path 1: Expand depot-free shortest paths `type_sp_next[tid]`. If the
//   concatenation is vertex-simple, cost == lower bound -> immediately optimal!
// Fast path 2: Greedy sequential Dijkstra avoiding visited + future terminals
//   to obtain a tight incumbent `ub_cost`.
// Exact phase: A* search over `(leg_idx, cur_node, visited_mask128)` strictly
//   below `ub_cost` using exact admissible heuristic `sp[cur][seq[leg+1]] + suffix[leg+1]`
//   and exact 128-bit reachability check.

struct SimplePathResult {
    bool found = false;
    bool hit_limit = false;
    long long cost = INF_COST;
    vector<pair<int, int>> arcs;
};

static bool dijkstra_avoiding(
    const vector<vector<Edge>>& adj_l,
    int src,
    int dst,
    Mask128 forbidden,
    long long cost_limit,
    long long& out_cost,
    vector<pair<int, int>>& out_arcs
) {
    int n = static_cast<int>(adj_l.size());
    forbidden.reset(src);
    forbidden.reset(dst);

    static thread_local vector<long long> dist;
    static thread_local vector<int> par;
    dist.assign(n, INF_COST);
    par.assign(n, -1);
    dist[src] = 0;

    using PQItem = pair<long long, int>;
    priority_queue<PQItem, vector<PQItem>, greater<PQItem>> pq;
    pq.push({0, src});

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        if (d >= cost_limit) return false;
        if (d > dist[u]) continue;
        if (u == dst) {
            out_cost = d;
            out_arcs.clear();
            int cur = dst;
            while (cur != src) {
                int p = par[cur];
                out_arcs.push_back({p, cur});
                cur = p;
            }
            reverse(out_arcs.begin(), out_arcs.end());
            return true;
        }
        for (const auto& e : adj_l[u]) {
            if (forbidden.test(e.to)) continue;
            long long nd = d + e.w;
            if (nd < dist[e.to] && nd < cost_limit) {
                dist[e.to] = nd;
                par[e.to] = u;
                pq.push({nd, e.to});
            }
        }
    }
    return false;
}

struct AStarStateKey {
    uint16_t leg;
    uint16_t node;
    uint64_t lo;
    uint64_t hi;
    bool operator==(const AStarStateKey& o) const {
        return leg == o.leg && node == o.node && lo == o.lo && hi == o.hi;
    }
};

struct AStarStateHash {
    size_t operator()(const AStarStateKey& k) const noexcept {
        uint64_t h = k.lo ^ (k.hi * 0x9e3779b97f4a7c15ULL);
        h ^= (static_cast<uint64_t>(k.leg) << 32) | k.node;
        h ^= (h >> 33);
        h *= 0xff51afd7ed558ccdULL;
        h ^= (h >> 33);
        return static_cast<size_t>(h);
    }
};

static SimplePathResult resolve_exact_ordered_simple_cycle(
    const Instance& inst,
    int tid,
    const vector<int>& seq,
    long long cost_limit,
    Timer* timer,
    int astar_node_cap = 300000
) {
    SimplePathResult res;
    if (cost_limit <= 0 || seq.size() < 3) return res;

    const auto& adj_l = inst.type_adj[tid];
    const auto& adj_m = inst.type_adj_mask[tid];
    const auto& sp_c = inst.type_sp_cost[tid];
    const auto& sp_n = inst.type_sp_next[tid];
    int depot = inst.depot;
    int num_legs = static_cast<int>(seq.size()) - 1; // seq[0] == depot, seq[num_legs] == depot

    // Compute exact suffix lower bounds
    vector<long long> suffix_sp(num_legs + 1, 0);
    for (int i = num_legs - 1; i >= 0; --i) {
        long long c = sp_c[seq[i]][seq[i + 1]];
        if (c >= INF_COST) return res;
        suffix_sp[i] = c + suffix_sp[i + 1];
    }
    long long lb_total = suffix_sp[0];
    if (lb_total >= cost_limit) return res;

    // Fast path 1: Expand depot-free shortest paths and verify vertex-simplicity
    {
        vector<pair<int, int>> arcs;
        Mask128 vis;
        bool simple = true;
        for (int i = 0; i < num_legs && simple; ++i) {
            int cur = seq[i];
            int dst = seq[i + 1];
            int steps = 0;
            while (cur != dst) {
                int nxt = sp_n[cur][dst];
                if (nxt < 0 || ++steps > inst.num_nodes + 1) {
                    simple = false;
                    break;
                }
                arcs.push_back({cur, nxt});
                bool is_final_arc = (i == num_legs - 1 && nxt == depot);
                if (nxt == depot) {
                    if (!is_final_arc) { simple = false; break; }
                } else {
                    if (vis.test(nxt)) { simple = false; break; }
                    vis.set(nxt);
                }
                cur = nxt;
            }
        }
        if (simple) {
            res.found = true;
            res.cost = lb_total;
            res.arcs = std::move(arcs);
            return res;
        }
    }

    // Precompute future terminal masks for each leg:
    // During leg `i` (from seq[i] to seq[i+1]), terminals seq[i+2 .. num_legs-1] are forbidden
    vector<Mask128> future_terms(num_legs);
    for (int i = 0; i < num_legs; ++i) {
        Mask128 fm;
        for (int j = i + 2; j < num_legs; ++j) fm.set(seq[j]);
        future_terms[i] = fm;
    }

    // Fast path 2: Greedy sequential Dijkstra avoiding visited + future terminals + depot
    long long ub_cost = cost_limit;
    vector<pair<int, int>> ub_arcs;
    {
        long long tot = 0;
        vector<pair<int, int>> g_arcs;
        Mask128 vis;
        bool ok = true;
        vector<pair<int, int>> leg_arcs;
        for (int i = 0; i < num_legs; ++i) {
            Mask128 forb = vis | future_terms[i];
            forb.set(depot);
            long long leg_c = INF_COST;
            if (!dijkstra_avoiding(adj_l, seq[i], seq[i + 1], forb, ub_cost - tot, leg_c, leg_arcs)) {
                ok = false;
                break;
            }
            tot += leg_c;
            for (const auto& e : leg_arcs) {
                g_arcs.push_back(e);
                if (e.second != depot) vis.set(e.second);
            }
        }
        if (ok && tot < ub_cost) {
            ub_cost = tot;
            ub_arcs = std::move(g_arcs);
            if (ub_cost == lb_total) {
                res.found = true;
                res.cost = ub_cost;
                res.arcs = std::move(ub_arcs);
                return res;
            }
        }
    }

    // Exact Phase: A* on physical graph E strictly below ub_cost
    // Precompute required remaining nodes (seq[i+1 .. num_legs]) for reachability pruning
    vector<Mask128> req_rem(num_legs);
    for (int i = 0; i < num_legs; ++i) {
        Mask128 rm;
        for (int j = i + 1; j <= num_legs; ++j) rm.set(seq[j]);
        req_rem[i] = rm;
    }

    Mask128 all_cust_mask;
    for (int v = 0; v < inst.num_nodes; ++v) {
        if (v != depot) all_cust_mask.set(v);
    }
    Mask128 depot_mask;
    depot_mask.set(depot);

    auto is_reachable = [&](int cur_node, int leg_idx, const Mask128& vis) -> bool {
        const Mask128& need = req_rem[leg_idx];
        Mask128 avail_expand = all_cust_mask & (~vis);
        Mask128 reach;
        reach.set(cur_node);
        Mask128 frontier = reach;
        while (frontier.any()) {
            if ((reach & need) == need) return true;
            Mask128 nf;
            uint64_t w = frontier.lo;
            while (w) {
                int u = __builtin_ctzll(w);
                w &= (w - 1);
                nf = nf | adj_m[u];
            }
            w = frontier.hi;
            while (w) {
                int u = 64 + __builtin_ctzll(w);
                w &= (w - 1);
                nf = nf | adj_m[u];
            }
            Mask128 allowed = avail_expand | depot_mask;
            Mask128 newly = nf & allowed & (~reach);
            reach = reach | newly;
            frontier = newly & avail_expand;
        }
        return (reach & need) == need;
    };

    struct NodeRec {
        int parent_idx;
        uint16_t leg;
        uint16_t node;
        Mask128 vis;
        long long g;
    };

    vector<NodeRec> pool;
    pool.reserve(4096);
    pool.push_back({-1, 0, static_cast<uint16_t>(depot), Mask128{}, 0});

    unordered_map<AStarStateKey, long long, AStarStateHash> best_g;
    best_g.reserve(4096);
    best_g[{0, static_cast<uint16_t>(depot), 0ULL, 0ULL}] = 0;

    struct PQEntry {
        long long f;
        long long g;
        int idx;
        bool operator>(const PQEntry& o) const {
            if (f != o.f) return f > o.f;
            return g > o.g;
        }
    };
    priority_queue<PQEntry, vector<PQEntry>, greater<PQEntry>> pq;
    pq.push({lb_total, 0, 0});

    auto reconstruct_prefix = [&](int idx) -> vector<pair<int, int>> {
        vector<pair<int, int>> arcs;
        int cur_i = idx;
        while (pool[cur_i].parent_idx != -1) {
            int p_i = pool[cur_i].parent_idx;
            arcs.push_back({pool[p_i].node, pool[cur_i].node});
            cur_i = p_i;
        }
        reverse(arcs.begin(), arcs.end());
        return arcs;
    };

    int expansions = 0;
    vector<pair<int, int>> ret_arcs;

    while (!pq.empty()) {
        auto top = pq.top();
        pq.pop();
        if (top.f >= ub_cost) break;

        const NodeRec cur_rec = pool[top.idx];
        AStarStateKey cur_key{cur_rec.leg, cur_rec.node, cur_rec.vis.lo, cur_rec.vis.hi};
        auto it_g = best_g.find(cur_key);
        if (it_g != best_g.end() && top.g > it_g->second) continue;

        if (++expansions > astar_node_cap || timer->is_timeout()) {
            res.hit_limit = true;
            break;
        }

        int leg = cur_rec.leg;
        int u = cur_rec.node;
        int target = seq[leg + 1];
        const Mask128& fterm = future_terms[leg];

        for (const auto& e : adj_l[u]) {
            int nxt = e.to;
            long long ng = top.g + e.w;
            if (ng >= ub_cost) continue;
            if (nxt == depot) continue; // final return leg handled directly via Dijkstra below
            if (cur_rec.vis.test(nxt)) continue;
            if (fterm.test(nxt)) continue;

            Mask128 nvis = cur_rec.vis;
            nvis.set(nxt);

            int nleg = leg;
            if (nxt == target) {
                nleg = leg + 1;
                // Direct exact return-leg completion once all q terminals are visited!
                if (nleg == num_legs - 1) {
                    long long ret_c = INF_COST;
                    if (dijkstra_avoiding(adj_l, nxt, depot, nvis, ub_cost - ng, ret_c, ret_arcs)) {
                        long long tot_c = ng + ret_c;
                        if (tot_c < ub_cost) {
                            ub_cost = tot_c;
                            ub_arcs = reconstruct_prefix(top.idx);
                            ub_arcs.push_back({u, nxt});
                            ub_arcs.insert(ub_arcs.end(), ret_arcs.begin(), ret_arcs.end());
                        }
                    }
                    continue;
                }
            }

            // Compute exact admissible heuristic
            long long h = sp_c[nxt][seq[nleg + 1]];
            if (h >= INF_COST) continue;
            long long nf = ng + h + suffix_sp[nleg + 1];
            if (nf >= ub_cost) continue;

            if (!is_reachable(nxt, nleg, nvis)) continue;

            AStarStateKey nkey{static_cast<uint16_t>(nleg), static_cast<uint16_t>(nxt), nvis.lo, nvis.hi};
            auto it_ng = best_g.find(nkey);
            if (it_ng == best_g.end() || ng < it_ng->second) {
                best_g[nkey] = ng;
                int nidx = static_cast<int>(pool.size());
                pool.push_back({top.idx, static_cast<uint16_t>(nleg), static_cast<uint16_t>(nxt), nvis, ng});
                pq.push({nf, ng, nidx});
            }
        }
    }

    if (!ub_arcs.empty()) {
        res.found = true;
        res.cost = ub_cost;
        res.arcs = std::move(ub_arcs);
    }
    return res;
}

// ============================================================================
// Mode 1: Exact Location-Consistent Multi-Vehicle GRAPHSEARCH (Qiu-LC)
// ============================================================================
class QiuLCExactSolver {
public:
    const Instance& inst;
    Timer* timer;
    bool sym_break;

    vector<int> req_used;        // 1 if request r is served by current or earlier vehicle
    vector<int> req_onboard;     // 1 if request r is currently onboard the active vehicle
    int onboard_cnt = 0;

    // Precomputed requests grouped by pickup node (sorted descending by revenue)
    vector<vector<int>> reqs_at_pk;
    // Per-vehicle state
    vector<int> node_visited;    // 1 if customer node v has been visited by current vehicle
    vector<int> cur_term_seq;    // [depot, v_1, ..., v_q]
    vector<int> cur_veh_reqs;
    vector<VehPlan> cur_fleet;

    FleetPlan best_plan;
    long long max_aborted_ub = -INF_COST;
    bool incomplete_search = false;
    uint64_t nodes_visited = 0;
    uint64_t astar_calls = 0;

    QiuLCExactSolver(const Instance& ins, Timer* tm, bool sb)
        : inst(ins), timer(tm), sym_break(sb && ins.all_homogeneous) {
        req_used.assign(inst.num_reqs, 0);
        req_onboard.assign(inst.num_reqs, 0);
        node_visited.assign(inst.num_nodes, 0);
        reqs_at_pk.resize(inst.num_nodes);
        for (int r = 0; r < inst.num_reqs; ++r) {
            reqs_at_pk[inst.reqs[r].pk].push_back(r);
        }
        for (int v = 0; v < inst.num_nodes; ++v) {
            sort(reqs_at_pk[v].begin(), reqs_at_pk[v].end(), [&](int a, int b) {
                return inst.reqs[a].rev > inst.reqs[b].rev;
            });
        }
        cur_fleet.resize(inst.num_vehs);
        best_plan.vehs.resize(inst.num_vehs);
        best_plan.total_profit = 0;
        best_plan.best_time_sec = 0.0;
    }

    inline void record_abort(long long ub) {
        incomplete_search = true;
        if (ub > max_aborted_ub) max_aborted_ub = ub;
    }

    // Compute exact admissible upper bound for current search state
    long long compute_node_ub(
        int veh_idx, int k_rem, int cur_loc,
        long long veh_rev, long long veh_lb_cost, long long acc_profit,
        int prev_min_req
    ) const {
        int tid = inst.veh_type_id[veh_idx];
        const auto& sp_c = inst.type_sp_cost[tid];
        int depot = inst.depot;

        // 1. Lower bound on remaining travel cost of active vehicle
        long long min_rem_cost = 0;
        if (onboard_cnt == 0) {
            min_rem_cost = (cur_loc == depot) ? 0 : sp_c[cur_loc][depot];
            if (min_rem_cost >= INF_COST) return -INF_COST;
        } else {
            // Must visit every onboard request's delivery node and then return to depot
            for (int r = 0; r < inst.num_reqs; ++r) {
                if (!req_onboard[r]) continue;
                int dp = inst.reqs[r].dp;
                long long c1 = sp_c[cur_loc][dp];
                long long c2 = sp_c[dp][depot];
                if (c1 >= INF_COST || c2 >= INF_COST) return -INF_COST;
                if (c1 + c2 > min_rem_cost) min_rem_cost = c1 + c2;
            }
        }

        // 2. Upper bound on additional revenue from remaining unassigned requests
        long long add_rev = 0;
        for (int r = 0; r < inst.num_reqs; ++r) {
            if (req_used[r]) continue;
            if (inst.reqs[r].rev <= 0) continue;
            if (sym_break && r <= prev_min_req) continue;
            if (k_rem == 1) {
                // Last vehicle: request can only be served if pk & dp are unvisited
                // and capacity >= demand (for non-degenerate requests)
                const Request& rq = inst.reqs[r];
                if (node_visited[rq.pk] || node_visited[rq.dp]) continue;
                if (rq.pk != rq.dp && rq.dem > inst.vehs[veh_idx].cap) continue;
            }
            add_rev += inst.reqs[r].rev;
        }

        return acc_profit + veh_rev - veh_lb_cost - min_rem_cost + add_rev;
    }

    // DFS over terminal visits for active vehicle `veh_idx`
    void dfs_vehicle(
        int veh_idx, int k_rem, int cur_loc, long long cur_load,
        long long veh_rev, long long veh_lb_cost, long long acc_profit,
        int prev_min_req
    ) {
        nodes_visited++;
        long long node_ub = compute_node_ub(veh_idx, k_rem, cur_loc, veh_rev, veh_lb_cost, acc_profit, prev_min_req);
        if (node_ub <= best_plan.total_profit) return;

        if (timer->is_timeout()) {
            record_abort(node_ub);
            return;
        }

        int tid = inst.veh_type_id[veh_idx];
        const auto& sp_c = inst.type_sp_cost[tid];
        int depot = inst.depot;

        // Option A: Close active vehicle if onboard is empty and >= 1 request served
        if (onboard_cnt == 0 && !cur_veh_reqs.empty()) {
            long long ret_lb = sp_c[cur_loc][depot];
            if (ret_lb < INF_COST) {
                // Compute maximum remaining revenue available for subsequent vehicles
                int cur_min_req = *min_element(cur_veh_reqs.begin(), cur_veh_reqs.end());
                long long rem_rev_next = 0;
                if (k_rem > 1) {
                    for (int r = 0; r < inst.num_reqs; ++r) {
                        if (req_used[r] || inst.reqs[r].rev <= 0) continue;
                        if (sym_break && r <= cur_min_req) continue;
                        rem_rev_next += inst.reqs[r].rev;
                    }
                }
                // Only worth resolving exact simple cycle if even metric-closure cost can beat incumbent
                long long max_cost_allowed = (acc_profit + veh_rev + rem_rev_next) - best_plan.total_profit;
                if (veh_lb_cost + ret_lb < max_cost_allowed) {
                    vector<int> full_seq = cur_term_seq;
                    full_seq.push_back(depot);
                    astar_calls++;
                    auto sp_res = resolve_exact_ordered_simple_cycle(inst, tid, full_seq, max_cost_allowed, timer);
                    if (sp_res.hit_limit) {
                        record_abort(node_ub);
                    }
                    if (sp_res.found) {
                        long long true_cost = sp_res.cost;
                        long long veh_prof = veh_rev - true_cost;
                        long long new_acc = acc_profit + veh_prof;

                        cur_fleet[veh_idx].arcs = std::move(sp_res.arcs);
                        cur_fleet[veh_idx].reqs = cur_veh_reqs;
                        cur_fleet[veh_idx].rev = veh_rev;
                        cur_fleet[veh_idx].cost = true_cost;
                        cur_fleet[veh_idx].profit = veh_prof;

                        if (new_acc > best_plan.total_profit) {
                            best_plan.total_profit = new_acc;
                            best_plan.best_time_sec = timer->elapsed();
                            best_plan.vehs = cur_fleet;
                            printf("[Incumbent] Time: %.3fs | Obj: %lld\n",
                                   best_plan.best_time_sec, best_plan.total_profit);
                            fflush(stdout);
                        }

                        // Recurse to next vehicle k_rem - 1
                        if (k_rem > 1 && new_acc + rem_rev_next > best_plan.total_profit && !timer->timed_out) {
                            // Save current vehicle's local state before starting next vehicle
                            vector<int> saved_visited = node_visited;
                            vector<int> saved_seq = cur_term_seq;
                            vector<int> saved_reqs = cur_veh_reqs;

                            fill(node_visited.begin(), node_visited.end(), 0);
                            cur_term_seq.clear();
                            cur_term_seq.push_back(depot);
                            cur_veh_reqs.clear();

                            dfs_vehicle(veh_idx + 1, k_rem - 1, depot, 0, 0, 0, new_acc, cur_min_req);

                            node_visited = std::move(saved_visited);
                            cur_term_seq = std::move(saved_seq);
                            cur_veh_reqs = std::move(saved_reqs);
                        }

                        cur_fleet[veh_idx] = VehPlan{};
                    }
                }
            }
            if (timer->timed_out) {
                record_abort(node_ub);
                return;
            }
        }

        // Collect candidate next physical terminal nodes (mutually exclusive Category 1 & Category 2):
        //   Category 1: Delivery nodes of currently onboard requests (mandatory dropoff, optional pickup)
        //   Category 2: Unvisited pickup nodes of available requests not in Category 1 (mandatory >=1 pickup)
        vector<pair<int, bool>> cand_nodes; // (node, has_mandatory_dropoff)
        Mask128 added_cand;

        // Category 1 (prioritize deliveries first to free capacity & produce valid incumbents quickly)
        for (int r = 0; r < inst.num_reqs; ++r) {
            if (!req_onboard[r]) continue;
            int dp = inst.reqs[r].dp;
            if (!added_cand.test(dp)) {
                added_cand.set(dp);
                cand_nodes.push_back({dp, true});
            }
        }
        // Sort Category 1 by shortest distance from cur_loc
        sort(cand_nodes.begin(), cand_nodes.end(), [&](const auto& a, const auto& b) {
            return sp_c[cur_loc][a.first] < sp_c[cur_loc][b.first];
        });
        size_t cat1_end = cand_nodes.size();

        // Category 2: Pickup nodes of available requests
        long long cap = inst.vehs[veh_idx].cap;
        for (int r = 0; r < inst.num_reqs; ++r) {
            if (req_used[r]) continue;
            if (sym_break && r <= prev_min_req) continue;
            const Request& rq = inst.reqs[r];
            int pk = rq.pk;
            if (node_visited[pk] || added_cand.test(pk)) continue;
            if (rq.pk != rq.dp) {
                if (node_visited[rq.dp]) continue;
                if (cur_load + rq.dem > cap) continue;
            }
            if (sp_c[cur_loc][pk] >= INF_COST) continue;
            added_cand.set(pk);
            cand_nodes.push_back({pk, false});
        }
        // Order Category 2 by highest available revenue / nearest distance heuristic
        sort(cand_nodes.begin() + static_cast<ptrdiff_t>(cat1_end), cand_nodes.end(),
             [&](const auto& a, const auto& b) {
                 long long ca = sp_c[cur_loc][a.first];
                 long long cb = sp_c[cur_loc][b.first];
                 long long ra = 0, rb = 0;
                 for (int r : reqs_at_pk[a.first]) if (!req_used[r]) ra += inst.reqs[r].rev;
                 for (int r : reqs_at_pk[b.first]) if (!req_used[r]) rb += inst.reqs[r].rev;
                 return (ra - ca) > (rb - cb);
             });

        // Branch on each candidate next terminal node v
        for (const auto& [v, has_drop] : cand_nodes) {
            long long leg_c = sp_c[cur_loc][v];
            if (leg_c >= INF_COST) continue;

            // Step 1: Enter node v & deterministically unload ALL onboard requests with dp == v
            node_visited[v] = 1;
            cur_term_seq.push_back(v);

            vector<int> dropped;
            long long load_after_drop = cur_load;
            if (has_drop) {
                for (int r = 0; r < inst.num_reqs; ++r) {
                    if (req_onboard[r] && inst.reqs[r].dp == v) {
                        req_onboard[r] = 0;
                        onboard_cnt--;
                        load_after_drop -= inst.reqs[r].dem;
                        dropped.push_back(r);
                    }
                }
            }

            // Step 2: Collect eligible pickup requests at node v
            vector<int> avail_pk;
            for (int r : reqs_at_pk[v]) {
                if (req_used[r]) continue;
                if (sym_break && r <= prev_min_req) continue;
                const Request& rq = inst.reqs[r];
                if (rq.pk != rq.dp) {
                    if (node_visited[rq.dp]) continue; // delivery node already visited earlier
                    if (load_after_drop + rq.dem > cap) continue;
                }
                avail_pk.push_back(r);
            }

            // Step 3: Branch over subsets of `avail_pk` picked up at node v
            // (If !has_drop, must pick up at least one request; if has_drop, empty subset is allowed.)
            branch_pickups_at_node(
                veh_idx, k_rem, v, load_after_drop,
                veh_rev, veh_lb_cost + leg_c, acc_profit, prev_min_req,
                avail_pk, 0, has_drop, false
            );

            // Restore deterministic dropoffs and node visit
            for (int r : dropped) {
                req_onboard[r] = 1;
                onboard_cnt++;
            }
            cur_term_seq.pop_back();
            node_visited[v] = 0;

            if (timer->timed_out) {
                record_abort(node_ub);
                return;
            }
        }
    }

    // Enumerate feasible pickup subsets at physical vertex `v` (usually 0..3 eligible requests)
    void branch_pickups_at_node(
        int veh_idx, int k_rem, int v, long long cur_load,
        long long veh_rev, long long veh_lb_cost, long long acc_profit,
        int prev_min_req,
        const vector<int>& avail_pk, size_t idx, bool has_drop, bool picked_any
    ) {
        if (timer->timed_out) return;
        if (idx == avail_pk.size()) {
            if (!has_drop && !picked_any) return; // Category 2 node must accept >= 1 request
            dfs_vehicle(veh_idx, k_rem, v, cur_load, veh_rev, veh_lb_cost, acc_profit, prev_min_req);
            return;
        }

        int r = avail_pk[idx];
        const Request& rq = inst.reqs[r];
        long long cap = inst.vehs[veh_idx].cap;
        bool is_degen = (rq.pk == rq.dp);

        // Branch 1: Accept request r (if capacity allows)
        if (is_degen || cur_load + rq.dem <= cap) {
            req_used[r] = 1;
            cur_veh_reqs.push_back(r);
            if (!is_degen) {
                req_onboard[r] = 1;
                onboard_cnt++;
            }
            branch_pickups_at_node(
                veh_idx, k_rem, v, cur_load + (is_degen ? 0 : rq.dem),
                veh_rev + rq.rev, veh_lb_cost, acc_profit, prev_min_req,
                avail_pk, idx + 1, has_drop, true
            );
            if (!is_degen) {
                req_onboard[r] = 0;
                onboard_cnt--;
            }
            cur_veh_reqs.pop_back();
            req_used[r] = 0;
            if (timer->timed_out) return;
        }

        // Branch 2: Skip request r at node v
        // Optimization: For a positive-revenue degenerate request (pk == dp, zero load cost),
        // if this is the last vehicle (k_rem == 1), skipping it is strictly dominated.
        if (!(is_degen && rq.rev > 0 && k_rem == 1)) {
            branch_pickups_at_node(
                veh_idx, k_rem, v, cur_load,
                veh_rev, veh_lb_cost, acc_profit, prev_min_req,
                avail_pk, idx + 1, has_drop, picked_any
            );
        }
    }

    pair<FleetPlan, long long> run() {
        cur_term_seq.clear();
        cur_term_seq.push_back(inst.depot);
        cur_veh_reqs.clear();
        dfs_vehicle(0, inst.num_vehs, inst.depot, 0, 0, 0, 0, -1);

        long long final_ub = best_plan.total_profit;
        if (incomplete_search || timer->timed_out) {
            long long total_pos_rev = 0;
            for (const auto& r : inst.reqs) if (r.rev > 0) total_pos_rev += r.rev;
            long long ub_cand = (max_aborted_ub > -INF_COST) ? max_aborted_ub : total_pos_rev;
            final_ub = max(best_plan.total_profit, min(ub_cand, total_pos_rev));
        }
        return {best_plan, final_ub};
    }
};

// ============================================================================
// Mode 2: Original Qiu et al. (2017) Request-Based GRAPHSEARCH (Relaxed)
// ============================================================================
// Faithful to QiuPPDSP.pdf Section 4.2 (pp. 11-12): operates on the metric
// closure (`dist_fw`), allowing physical vertex revisits across different
// requests or shortest-path overlaps (strict relaxation of our location model).
class QiuOrigRelaxedSolver {
public:
    const Instance& inst;
    Timer* timer;
    bool sym_break;

    vector<int> in_P;
    vector<int> in_D;
    int onboard_cnt = 0;

    struct RawRoute {
        vector<int> events;
        vector<int> served;
        long long rev = 0;
        long long cost = 0;
        long long profit = 0;
    };
    vector<RawRoute> cur_routes;
    vector<RawRoute> best_routes;
    long long best_profit = 0;
    double best_time_sec = 0.0;
    long long max_aborted_ub = -INF_COST;
    uint64_t nodes_visited = 0;

    QiuOrigRelaxedSolver(const Instance& ins, Timer* tm, bool sb)
        : inst(ins), timer(tm), sym_break(sb && ins.all_homogeneous) {
        in_P.assign(inst.num_reqs, 1);
        in_D.assign(inst.num_reqs, 0);
        cur_routes.resize(inst.num_vehs);
        best_routes.resize(inst.num_vehs);
    }

    void dfs(int veh_idx, int k_rem, int cur_loc, long long cur_load,
             long long veh_rev, long long veh_cost, long long acc_profit,
             int prev_min_req) {
        nodes_visited++;
        if (k_rem == 0) return;

        long long rem_rev = 0;
        for (int r = 0; r < inst.num_reqs; ++r) {
            if (in_P[r] && inst.reqs[r].rev > 0 && (!sym_break || r > prev_min_req)) {
                rem_rev += inst.reqs[r].rev;
            }
        }
        long long min_ret = (cur_loc == inst.depot) ? 0 : inst.arc_cost_fw(veh_idx, cur_loc, inst.depot);
        long long node_ub = acc_profit + veh_rev - veh_cost - min_ret + rem_rev;
        if (node_ub <= best_profit) return;

        if (timer->is_timeout()) {
            if (node_ub > max_aborted_ub) max_aborted_ub = node_ub;
            return;
        }

        // Close current vehicle when onboard is empty
        if (onboard_cnt == 0 && !cur_routes[veh_idx].served.empty()) {
            long long tot_c = veh_cost + inst.arc_cost_fw(veh_idx, cur_loc, inst.depot);
            long long v_prof = veh_rev - tot_c;
            long long new_acc = acc_profit + v_prof;

            cur_routes[veh_idx].rev = veh_rev;
            cur_routes[veh_idx].cost = tot_c;
            cur_routes[veh_idx].profit = v_prof;

            if (new_acc > best_profit) {
                best_profit = new_acc;
                best_time_sec = timer->elapsed();
                best_routes = cur_routes;
                printf("[Incumbent] Time: %.3fs | Obj: %lld\n", best_time_sec, best_profit);
                fflush(stdout);
            }

            if (k_rem > 1 && rem_rev > 0) {
                int cmin = *min_element(cur_routes[veh_idx].served.begin(),
                                        cur_routes[veh_idx].served.end());
                dfs(veh_idx + 1, k_rem - 1, inst.depot, 0, 0, 0, new_acc, cmin);
            }

            cur_routes[veh_idx].rev = 0;
            cur_routes[veh_idx].cost = 0;
            cur_routes[veh_idx].profit = 0;
            if (timer->timed_out) {
                if (node_ub > max_aborted_ub) max_aborted_ub = node_ub;
                return;
            }
        }

        // Deliver onboard request
        for (int r = 0; r < inst.num_reqs; ++r) {
            if (!in_D[r]) continue;
            const Request& rq = inst.reqs[r];
            long long sc = inst.arc_cost_fw(veh_idx, cur_loc, rq.dp);
            in_D[r] = 0;
            onboard_cnt--;
            cur_routes[veh_idx].events.push_back(-r - 1);

            dfs(veh_idx, k_rem, rq.dp, cur_load - rq.dem, veh_rev, veh_cost + sc, acc_profit, prev_min_req);

            cur_routes[veh_idx].events.pop_back();
            onboard_cnt++;
            in_D[r] = 1;
            if (timer->timed_out) {
                if (node_ub > max_aborted_ub) max_aborted_ub = node_ub;
                return;
            }
        }

        // Pick up available request
        long long cap = inst.vehs[veh_idx].cap;
        for (int r = 0; r < inst.num_reqs; ++r) {
            if (!in_P[r]) continue;
            if (sym_break && r <= prev_min_req) continue;
            const Request& rq = inst.reqs[r];
            bool is_degen = (rq.pk == rq.dp);
            if (!is_degen && cur_load + rq.dem > cap) continue;
            long long sc = inst.arc_cost_fw(veh_idx, cur_loc, rq.pk);

            in_P[r] = 0;
            if (!is_degen) { in_D[r] = 1; onboard_cnt++; }
            cur_routes[veh_idx].events.push_back(r);
            cur_routes[veh_idx].served.push_back(r);

            dfs(veh_idx, k_rem, rq.pk, cur_load + (is_degen ? 0 : rq.dem),
                veh_rev + rq.rev, veh_cost + sc, acc_profit, prev_min_req);

            cur_routes[veh_idx].served.pop_back();
            cur_routes[veh_idx].events.pop_back();
            if (!is_degen) { onboard_cnt--; in_D[r] = 0; }
            in_P[r] = 1;
            if (timer->timed_out) {
                if (node_ub > max_aborted_ub) max_aborted_ub = node_ub;
                return;
            }
        }
    }

    tuple<FleetPlan, long long, bool> run() {
        dfs(0, inst.num_vehs, inst.depot, 0, 0, 0, 0, -1);

        FleetPlan plan;
        plan.vehs.resize(inst.num_vehs);
        plan.total_profit = best_profit;
        plan.best_time_sec = best_time_sec;
        bool all_simple = true;

        for (int t = 0; t < inst.num_vehs; ++t) {
            const auto& rr = best_routes[t];
            plan.vehs[t].reqs = rr.served;
            plan.vehs[t].rev = rr.rev;
            plan.vehs[t].cost = rr.cost;
            plan.vehs[t].profit = rr.profit;
            if (rr.served.empty()) continue;

            int cur = inst.depot;
            Mask128 vis;
            for (int ev : rr.events) {
                int nxt_loc = (ev >= 0) ? inst.reqs[ev].pk : inst.reqs[-ev - 1].dp;
                auto seg = inst.expand_fw_sp(cur, nxt_loc);
                for (const auto& e : seg) {
                    plan.vehs[t].arcs.push_back(e);
                    if (e.second == inst.depot || vis.test(e.second)) all_simple = false;
                    else vis.set(e.second);
                }
                cur = nxt_loc;
            }
            auto ret_seg = inst.expand_fw_sp(cur, inst.depot);
            for (size_t i = 0; i < ret_seg.size(); ++i) {
                const auto& e = ret_seg[i];
                plan.vehs[t].arcs.push_back(e);
                bool is_last = (i + 1 == ret_seg.size() && e.second == inst.depot);
                if (!is_last) {
                    if (e.second == inst.depot || vis.test(e.second)) all_simple = false;
                    else vis.set(e.second);
                }
            }
        }

        long long final_ub = best_profit;
        if (timer->timed_out) {
            long long total_pos_rev = 0;
            for (const auto& r : inst.reqs) if (r.rev > 0) total_pos_rev += r.rev;
            long long ub_cand = (max_aborted_ub > -INF_COST) ? max_aborted_ub : total_pos_rev;
            final_ub = max(best_profit, min(ub_cand, total_pos_rev));
        }
        return {plan, final_ub, all_simple};
    }
};

// ============================================================================
// Standardized `.sol.json` Dump & Console Summary
// ============================================================================
static bool write_sol_json(
    const string& json_path,
    const Instance& inst,
    const string& method_label,
    const FleetPlan& plan,
    bool optimal,
    long long best_bound,
    double wall_sec,
    bool all_simple
) {
    ofstream jf(json_path);
    if (!jf) {
        cerr << "[Error] Cannot open JSON output path: " << json_path << "\n";
        return false;
    }
    jf << "{\n";
    jf << "  \"instance\": \"" << inst.name << "\",\n";
    jf << "  \"reqs\": " << inst.num_reqs << ",\n";
    jf << "  \"vehs\": " << inst.num_vehs << ",\n";
    jf << "  \"k\": " << inst.knn << ",\n";
    jf << "  \"method\": \"" << method_label << "\",\n";
    jf << "  \"has_solution\": true,\n";
    jf << "  \"optimal\": " << (optimal ? "true" : "false") << ",\n";
    jf << "  \"status\": \"" << (optimal ? "OPTIMAL" : "TIMEOUT") << "\",\n";
    jf << "  \"reported_obj\": " << plan.total_profit << ",\n";
    jf << "  \"best_bound\": " << best_bound << ",\n";
    jf << "  \"time_to_best_sec\": " << fixed << setprecision(6) << plan.best_time_sec << ",\n";
    jf << "  \"wall_sec\": " << fixed << setprecision(6) << wall_sec << ",\n";
    jf << "  \"all_routes_location_simple\": " << (all_simple ? "true" : "false") << ",\n";
    jf << "  \"vehicles\": [\n";
    for (int t = 0; t < inst.num_vehs; ++t) {
        const auto& vp = plan.vehs[t];
        jf << "    {\"id\": " << t << ", \"arcs\": [";
        for (size_t i = 0; i < vp.arcs.size(); ++i) {
            if (i) jf << ", ";
            jf << "[" << vp.arcs[i].first << ", " << vp.arcs[i].second << "]";
        }
        jf << "], \"requests\": [";
        for (size_t i = 0; i < vp.reqs.size(); ++i) {
            if (i) jf << ", ";
            jf << vp.reqs[i];
        }
        jf << "]}" << (t + 1 < inst.num_vehs ? "," : "") << "\n";
    }
    jf << "  ]\n";
    jf << "}\n";
    return true;
}

static void print_usage(const char* prog) {
    cerr << "Usage: " << prog << " [options]\n"
         << "Required options:\n"
         << "  --instance <name>     Benchmark instance name (e.g., P-n19-k2)\n"
         << "  --reqs <int>          Number of requests |R|\n"
         << "  --vehs <int>          Number of vehicles |T|\n"
         << "  --knn <int>           k-NN parameter (e.g., 3, 4, 5, or 0)\n"
         << "Optional options:\n"
         << "  --dir <path>          Directory containing the 4 CSV files (default: .)\n"
         << "  --mode <mode>         lc_exact (default) | orig_relaxed\n"
         << "  --time <sec>          Wall-clock time limit in seconds (default: 3600)\n"
         << "  --dump_json <path>    Write standardized T1 .sol.json output\n"
         << "  --no_sym_break        Disable homogeneous fleet symmetry breaking\n";
}

int main(int argc, char** argv) {
    string dir = ".";
    string inst_name;
    int req_cnt = -1, veh_cnt = -1, knn = -1;
    string mode = "lc_exact";
    double time_limit = 3600.0;
    string dump_json;
    bool sym_break = true;

    for (int i = 1; i < argc; ++i) {
        string a = argv[i];
        if (a == "--help" || a == "-h") { print_usage(argv[0]); return 0; }
        else if (a == "--dir" && i + 1 < argc) dir = argv[++i];
        else if (a == "--instance" && i + 1 < argc) inst_name = argv[++i];
        else if (a == "--reqs" && i + 1 < argc) req_cnt = atoi(argv[++i]);
        else if (a == "--vehs" && i + 1 < argc) veh_cnt = atoi(argv[++i]);
        else if (a == "--knn" && i + 1 < argc) knn = atoi(argv[++i]);
        else if (a == "--mode" && i + 1 < argc) mode = argv[++i];
        else if (a == "--time" && i + 1 < argc) time_limit = atof(argv[++i]);
        else if (a == "--dump_json" && i + 1 < argc) dump_json = argv[++i];
        else if (a == "--no_sym_break") sym_break = false;
        else {
            cerr << "[Error] Unknown or incomplete argument: " << a << "\n";
            print_usage(argv[0]);
            return 1;
        }
    }

    if (inst_name.empty() || req_cnt <= 0 || veh_cnt <= 0 || knn < 0) {
        print_usage(argv[0]);
        return 1;
    }

    Instance inst;
    if (!inst.load(dir, inst_name, req_cnt, veh_cnt, knn)) return 2;

    Timer timer;
    timer.start(time_limit);

    FleetPlan plan;
    long long best_bound = 0;
    bool optimal = false;
    bool all_simple = true;
    uint64_t dfs_nodes = 0;
    uint64_t astar_cnt = 0;
    string method_label = (mode == "lc_exact") ? "qiu_lc" : "qiu_orig_relaxed";

    if (mode == "lc_exact") {
        QiuLCExactSolver solver(inst, &timer, sym_break);
        auto [pl, ub] = solver.run();
        plan = std::move(pl);
        best_bound = ub;
        optimal = (!timer.timed_out && !solver.incomplete_search);
        all_simple = true;
        dfs_nodes = solver.nodes_visited;
        astar_cnt = solver.astar_calls;
    } else if (mode == "orig_relaxed") {
        QiuOrigRelaxedSolver solver(inst, &timer, sym_break);
        auto [pl, ub, simp] = solver.run();
        plan = std::move(pl);
        best_bound = ub;
        optimal = !timer.timed_out;
        all_simple = simp;
        dfs_nodes = solver.nodes_visited;
    } else {
        cerr << "[Error] Unknown mode: " << mode << " (expected lc_exact or orig_relaxed)\n";
        return 3;
    }

    double wall_sec = timer.elapsed();

    if (!dump_json.empty()) {
        if (!write_sol_json(dump_json, inst, method_label, plan, optimal, best_bound, wall_sec, all_simple)) {
            return 4;
        }
    }

    long long tot_rev = 0, tot_cost = 0;
    for (int t = 0; t < inst.num_vehs; ++t) {
        tot_rev += plan.vehs[t].rev;
        tot_cost += plan.vehs[t].cost;
    }

    printf("[Qiu-%s] INSTANCE: %s | reqs=%d vehs=%d knn=%d\n",
           mode.c_str(), inst.name.c_str(), inst.num_reqs, inst.num_vehs, inst.knn);
    printf("[Qiu-%s] STATUS: %s\n", mode.c_str(), optimal ? "OPTIMAL" : "TIMEOUT");
    printf("[Qiu-%s] BEST OBJ: %lld\n", mode.c_str(), plan.total_profit);
    printf("[Qiu-%s] BEST BOUND: %lld\n", mode.c_str(), best_bound);
    printf("[Qiu-%s] Time_to_Best: %.3f sec\n", mode.c_str(), plan.best_time_sec);
    printf("[Qiu-%s] Runtime: %.3f sec\n", mode.c_str(), wall_sec);
    printf("[Qiu-%s] DFS_Nodes: %llu | PathResolves: %llu\n",
           mode.c_str(),
           static_cast<unsigned long long>(dfs_nodes),
           static_cast<unsigned long long>(astar_cnt));
    printf("[Qiu-%s] AllRoutesLocationSimple: %s\n", mode.c_str(), all_simple ? "YES" : "NO");
    printf("======== PPDSP SOLUTION EVALUATION ========\n");
    printf("Total Collected Profit = %lld\n", tot_rev);
    printf("Total Routing Cost     = %lld\n", tot_cost);
    printf("Objective Value        = %lld\n", plan.total_profit);
    printf("===========================================\n");
    return 0;
}
