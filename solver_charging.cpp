// solver_charging.cpp
// C++ solver for the "advanced charging" layer of the scooter rebalancing task.
//
// It mirrors the design of solver_v2.cpp (own flat JSON parser, time-dependent
// A*, dynamic simulation with online re-planning) but adds the battery/charging
// model described in CHARGING_SOLVER_REPORT.md and benchmarks_charging/README.md:
//
//   * every station tracks `available`, `target`, `low` (needs charging);
//   * charging depots have `slots` and `charge_minutes`;
//   * a van can pickup_low -> drop_low (to charge) -> pickup_charged -> drop_charged.
//
// Algorithms used (course-approved list in allowed_algorithms.txt):
//   * A* graph search (fastest path with road closures);
//   * nearest-first construction (seed for the search, guaranteed complete);
//   * tabu search over self-contained "jobs" (relocate + swap), with a
//     selectable objective (distance / makespan / pareto / balanced) and an
//     aspiration criterion that keeps only valid, complete improvements.
//
// Output:
//   <solution>.json          - routes for the evaluator (with explicit edge_ids)
//   <solution>.reroutes.json - re-planning log for the visualizer
//
// Build:
//   g++ -O2 -std=c++17 -o solver_charging.exe solver_charging.cpp
//
// Run:
//   ./solver_charging.exe <case.json> <solution.json>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cctype>
#include <vector>
#include <string>
#include <queue>
#include <algorithm>
#include <unordered_map>
#include <tuple>
#include <functional>
#include <chrono>

using namespace std;

constexpr double EPS = 1e-9;
constexpr double INF = 1e18;

// ===========================================================================
// Flat JSON store + reader (same approach as solver_v2.cpp)
// ===========================================================================
struct JField {
    string k;
    int v_idx = -1;
};

struct JVal {
    int kind = 0; // 0=null, 1=bool, 2=num, 3=str, 4=arr, 5=obj
    bool b = false;
    double num = 0.0;
    string str;
    int start = 0;
    int count = 0;
};

struct JStore {
    vector<JVal> vals;
    vector<int> arr_items;
    vector<JField> obj_fields;
    bool ok = true;
    string err;

    int get_field(int obj_i, const string& key) const {
        if (obj_i < 0 || obj_i >= static_cast<int>(vals.size())) return -1;
        const JVal& v = vals[obj_i];
        if (v.kind != 5) return -1;
        int end_idx = v.start + v.count;
        if (v.start < 0 || end_idx > static_cast<int>(obj_fields.size())) return -1;
        for (int idx = v.start; idx < end_idx; ++idx) {
            if (obj_fields[idx].k == key) return obj_fields[idx].v_idx;
        }
        return -1;
    }

    int as_int(int idx, int def = 0) const {
        if (idx < 0 || idx >= static_cast<int>(vals.size())) return def;
        return vals[idx].kind == 2 ? static_cast<int>(llround(vals[idx].num)) : def;
    }

    double as_double(int idx, double def = 0.0) const {
        if (idx < 0 || idx >= static_cast<int>(vals.size())) return def;
        return vals[idx].kind == 2 ? vals[idx].num : def;
    }

    string as_str(int idx, const string& def = "") const {
        if (idx < 0 || idx >= static_cast<int>(vals.size())) return def;
        return vals[idx].kind == 3 ? vals[idx].str : def;
    }
};

class JReader {
    const string& s;
    size_t pos = 0;
    JStore& st;

    void ws() {
        while (pos < s.size() && isspace(static_cast<unsigned char>(s[pos]))) ++pos;
    }

    bool fail(const string& m) {
        if (st.ok) {
            st.ok = false;
            st.err = m + " at " + to_string(pos);
        }
        return false;
    }

    bool read_str(string& out) {
        ws();
        if (pos >= s.size() || s[pos] != '"') return fail("expected '\"'");
        ++pos;
        out.clear();
        while (pos < s.size() && s[pos] != '"') {
            if (s[pos] == '\\') {
                ++pos;
                if (pos >= s.size()) return fail("bad escape");
                if (s[pos] == 'n') out.push_back('\n');
                else if (s[pos] == 'r') out.push_back('\r');
                else if (s[pos] == 't') out.push_back('\t');
                else out.push_back(s[pos]);
            } else {
                out.push_back(s[pos]);
            }
            ++pos;
        }
        if (pos >= s.size() || s[pos] != '"') return fail("unterminated str");
        ++pos;
        return true;
    }

    bool read_num(double& out) {
        size_t start = pos;
        if (pos < s.size() && s[pos] == '-') ++pos;
        bool has_d = false;
        while (pos < s.size() && isdigit(static_cast<unsigned char>(s[pos]))) { ++pos; has_d = true; }
        if (pos < s.size() && s[pos] == '.') {
            ++pos;
            while (pos < s.size() && isdigit(static_cast<unsigned char>(s[pos]))) { ++pos; has_d = true; }
        }
        if (pos < s.size() && (s[pos] == 'e' || s[pos] == 'E')) {
            ++pos;
            if (pos < s.size() && (s[pos] == '+' || s[pos] == '-')) ++pos;
            while (pos < s.size() && isdigit(static_cast<unsigned char>(s[pos]))) { ++pos; has_d = true; }
        }
        if (!has_d) return fail("invalid number");
        char* end_ptr = nullptr;
        out = strtod(s.c_str() + start, &end_ptr);
        return true;
    }

    int read_arr() {
        ++pos; // '['
        int my_idx = static_cast<int>(st.vals.size());
        st.vals.emplace_back();
        st.vals[my_idx].kind = 4;

        vector<int> local_items;
        ws();
        if (pos < s.size() && s[pos] == ']') {
            ++pos;
            st.vals[my_idx].start = static_cast<int>(st.arr_items.size());
            st.vals[my_idx].count = 0;
            return my_idx;
        }

        while (pos < s.size()) {
            int child = read_val();
            if (child < 0) return -1;
            local_items.push_back(child);
            ws();
            if (pos < s.size() && s[pos] == ',') { ++pos; continue; }
            if (pos < s.size() && s[pos] == ']') {
                ++pos;
                st.vals[my_idx].start = static_cast<int>(st.arr_items.size());
                st.vals[my_idx].count = static_cast<int>(local_items.size());
                for (int x : local_items) st.arr_items.push_back(x);
                return my_idx;
            }
            fail("expected ',' or ']'");
            return -1;
        }
        fail("unterminated arr");
        return -1;
    }

    int read_obj() {
        ++pos; // '{'
        int my_idx = static_cast<int>(st.vals.size());
        st.vals.emplace_back();
        st.vals[my_idx].kind = 5;

        vector<JField> local_fields;
        ws();
        if (pos < s.size() && s[pos] == '}') {
            ++pos;
            st.vals[my_idx].start = static_cast<int>(st.obj_fields.size());
            st.vals[my_idx].count = 0;
            return my_idx;
        }

        while (pos < s.size()) {
            string k;
            if (!read_str(k)) return -1;
            ws();
            if (pos >= s.size() || s[pos] != ':') { fail("expected ':'"); return -1; }
            ++pos;
            int child = read_val();
            if (child < 0) return -1;
            local_fields.push_back(JField{move(k), child});
            ws();
            if (pos < s.size() && s[pos] == ',') { ++pos; continue; }
            if (pos < s.size() && s[pos] == '}') {
                ++pos;
                st.vals[my_idx].start = static_cast<int>(st.obj_fields.size());
                st.vals[my_idx].count = static_cast<int>(local_fields.size());
                for (auto& f : local_fields) st.obj_fields.push_back(move(f));
                return my_idx;
            }
            fail("expected ',' or '}'");
            return -1;
        }
        fail("unterminated obj");
        return -1;
    }

public:
    JReader(const string& src, JStore& store) : s(src), st(store) {
        if (s.size() >= 3 && static_cast<unsigned char>(s[0]) == 0xEF &&
            static_cast<unsigned char>(s[1]) == 0xBB && static_cast<unsigned char>(s[2]) == 0xBF) {
            pos = 3;
        }
    }

    int read_val() {
        ws();
        if (pos >= s.size()) { fail("unexpected EOF"); return -1; }
        char c = s[pos];
        if (c == '{') return read_obj();
        if (c == '[') return read_arr();
        if (c == '"') {
            string tmp;
            if (!read_str(tmp)) return -1;
            int idx = static_cast<int>(st.vals.size());
            JVal v;
            v.kind = 3;
            v.str = move(tmp);
            st.vals.push_back(move(v));
            return idx;
        }
        if (s.compare(pos, 4, "true") == 0) {
            pos += 4;
            int idx = static_cast<int>(st.vals.size());
            JVal v;
            v.kind = 1;
            v.b = true;
            st.vals.push_back(move(v));
            return idx;
        }
        if (s.compare(pos, 5, "false") == 0) {
            pos += 5;
            int idx = static_cast<int>(st.vals.size());
            JVal v;
            v.kind = 1;
            v.b = false;
            st.vals.push_back(move(v));
            return idx;
        }
        if (s.compare(pos, 4, "null") == 0) {
            pos += 4;
            int idx = static_cast<int>(st.vals.size());
            JVal v;
            v.kind = 0;
            st.vals.push_back(move(v));
            return idx;
        }
        double d = 0.0;
        if (!read_num(d)) return -1;
        int idx = static_cast<int>(st.vals.size());
        JVal v;
        v.kind = 2;
        v.num = d;
        st.vals.push_back(move(v));
        return idx;
    }
};

// ===========================================================================
// Case model (v2 + charging layer)
// ===========================================================================
struct Node {
    int idx = 0;
    string id;
    double x_km = 0.0;
    double y_km = 0.0;
    bool has_coords = false;
};

struct Edge {
    int idx = 0;
    string id;
    int from = -1;
    int to = -1;
    double distance_km = 0.0;
    double travel_minutes = 1.0;
    double close_at = 1e18;
};

struct Station {
    int idx = 0;
    string id;
    int node_idx = -1;
    int available = 0;
    int target = 0;
    int low = 0; // scooters that need charging
};

struct Charger {
    int idx = 0;
    string id;
    int node_idx = -1;
    int slots = 1;
    double charge_minutes = 60.0;
};

struct Truck {
    int idx = 0;
    string id;
    int start_node_idx = -1;
    int capacity = 10;
    int initial_load = 0;
};

struct Event {
    double at_minute = 0.0;
    vector<int> edge_idxs;
};

struct CaseC {
    string id;
    string period;
    double deadline_minutes = 180.0;
    vector<Node> nodes;
    vector<Edge> edges;
    vector<vector<int>> adj;
    vector<Station> stations;
    vector<Charger> chargers;
    vector<Truck> trucks;
    vector<Event> events;

    int find_node(const string& nid) const {
        for (size_t i = 0; i < nodes.size(); ++i) if (nodes[i].id == nid) return static_cast<int>(i);
        return -1;
    }
    int find_edge(const string& eid) const {
        for (size_t i = 0; i < edges.size(); ++i) if (edges[i].id == eid) return static_cast<int>(i);
        return -1;
    }
    int find_station(const string& sid) const {
        for (size_t i = 0; i < stations.size(); ++i) if (stations[i].id == sid) return static_cast<int>(i);
        return -1;
    }
    int find_charger(const string& cid) const {
        for (size_t i = 0; i < chargers.size(); ++i) if (chargers[i].id == cid) return static_cast<int>(i);
        return -1;
    }
    int find_truck(const string& tid) const {
        for (size_t i = 0; i < trucks.size(); ++i) if (trucks[i].id == tid) return static_cast<int>(i);
        return -1;
    }
};

static int node_of(const CaseC& c, const string& sid) {
    int si = c.find_station(sid);
    if (si >= 0) return c.stations[si].node_idx;
    int ci = c.find_charger(sid);
    if (ci >= 0) return c.chargers[ci].node_idx;
    return -1;
}

// ===========================================================================
// Path search
// ===========================================================================
struct PathResult {
    bool found = false;
    double minutes = 0.0;
    double km = 0.0;
    vector<int> edge_idxs; // edge indices, in order
};

static double heuristic_min(const CaseC& c, int u, int goal) {
    if (u < 0 || goal < 0 || u >= static_cast<int>(c.nodes.size()) || goal >= static_cast<int>(c.nodes.size())) return 0.0;
    if (!c.nodes[u].has_coords || !c.nodes[goal].has_coords) return 0.0;
    double d = hypot(c.nodes[u].x_km - c.nodes[goal].x_km, c.nodes[u].y_km - c.nodes[goal].y_km);
    return (d / 50.0) * 60.0; // optimistic lower bound on minutes
}

// Fastest path, tie-broken by distance (mirrors benchmarks_v2 RoadGraph.path).
static PathResult compute_path(const CaseC& c, int src, int dst, const vector<char>& closed) {
    PathResult r;
    if (src == dst) { r.found = true; return r; }
    int n = static_cast<int>(c.nodes.size());
    if (src < 0 || dst < 0 || src >= n || dst >= n) return r;

    vector<double> bt(n, INF), bk(n, INF);
    vector<int> pe(n, -1);
    priority_queue<tuple<double, double, int>, vector<tuple<double, double, int>>, greater<tuple<double, double, int>>> pq;
    bt[src] = 0.0;
    bk[src] = 0.0;
    pq.push({0.0, 0.0, src});
    while (!pq.empty()) {
        auto [t, km, u] = pq.top();
        pq.pop();
        if (t > bt[u] + 1e-9) continue;
        if (fabs(t - bt[u]) <= 1e-9 && km > bk[u] + 1e-9) continue;
        if (u == dst) {
            r.found = true;
            r.minutes = t;
            r.km = km;
            int cur = dst;
            while (cur != src) {
                int ei = pe[cur];
                if (ei < 0) { r.found = false; return r; }
                r.edge_idxs.push_back(ei);
                cur = c.edges[ei].from;
            }
            reverse(r.edge_idxs.begin(), r.edge_idxs.end());
            return r;
        }
        for (int ei : c.adj[u]) {
            if (closed[ei]) continue;
            const Edge& e = c.edges[ei];
            double nt = t + e.travel_minutes;
            double nkm = km + e.distance_km;
            if (nt < bt[e.to] - 1e-9 || (fabs(nt - bt[e.to]) <= 1e-9 && nkm < bk[e.to] - 1e-9)) {
                bt[e.to] = nt;
                bk[e.to] = nkm;
                pe[e.to] = ei;
                pq.push({nt, nkm, e.to});
            }
        }
    }
    return r;
}

struct PathCache {
    unordered_map<long long, PathResult> m;
    void clear() { m.clear(); }
};

static PathResult fastest_path(const CaseC& c, int src, int dst, const vector<char>& closed, PathCache& cache) {
    if (src == dst) { PathResult r; r.found = true; return r; }
    long long key = static_cast<long long>(src) * 100003LL + dst;
    auto it = cache.m.find(key);
    if (it != cache.m.end()) return it->second;
    PathResult r = compute_path(c, src, dst, closed);
    cache.m[key] = r;
    return r;
}

// A* used by the dynamic simulation. Only currently-closed edges are excluded
// (like the reference evaluator); the caller re-checks `closed` before each
// traversal and re-plans, so roads that close later are handled step by step.
static PathResult compute_path_dyn(const CaseC& c, int start, int goal, double depart, const vector<char>& closed) {
    PathResult r;
    if (start == goal) { r.found = true; r.minutes = depart; return r; }
    int n = static_cast<int>(c.nodes.size());
    if (start < 0 || goal < 0 || start >= n || goal >= n) return r;

    vector<double> bt(n, INF), bk(n, INF);
    vector<int> pe(n, -1);
    priority_queue<tuple<double, double, int>, vector<tuple<double, double, int>>, greater<tuple<double, double, int>>> pq;
    bt[start] = depart;
    bk[start] = 0.0;
    pq.push({depart + heuristic_min(c, start, goal), 0.0, start});
    while (!pq.empty()) {
        auto [f, km, u] = pq.top();
        pq.pop();
        double t = bt[u];
        if (f > t + heuristic_min(c, u, goal) + 1e-6) continue;
        if (u == goal) {
            r.found = true;
            r.minutes = t;
            r.km = bk[goal];
            int cur = goal;
            while (cur != start) {
                int ei = pe[cur];
                if (ei < 0) { r.found = false; return r; }
                r.edge_idxs.push_back(ei);
                cur = c.edges[ei].from;
            }
            reverse(r.edge_idxs.begin(), r.edge_idxs.end());
            return r;
        }
        for (int ei : c.adj[u]) {
            if (closed[ei]) continue;
            const Edge& e = c.edges[ei];
            double nt = t + e.travel_minutes;
            double nkm = bk[u] + e.distance_km;
            if (nt <= c.deadline_minutes + EPS) {
                if (nt < bt[e.to] - 1e-7 || (fabs(nt - bt[e.to]) <= 1e-7 && nkm < bk[e.to] - 1e-7)) {
                    bt[e.to] = nt;
                    bk[e.to] = nkm;
                    pe[e.to] = ei;
                    pq.push({nt + heuristic_min(c, e.to, goal), nkm, e.to});
                }
            }
        }
    }
    return r;
}

// ===========================================================================
// Charging model (mirrors benchmarks_charging/charging_benchmark.py)
// ===========================================================================
enum CAct { PL = 0, DL = 1, PC = 2, DC = 3 }; // pickup_low, drop_low, pickup_charged, drop_charged

struct CStop {
    string sid;
    int pl = 0, dl = 0, pc = 0, dc = 0;
};

struct CPlan {
    string truck_id;
    vector<CStop> stops;
};

struct CStopOut {
    string sid;
    int pl = 0, dl = 0, pc = 0, dc = 0;
    vector<string> edge_ids;
};

struct CRouteOut {
    string truck_id;
    vector<CStopOut> stops;
};

struct RerouteLog {
    double at_minute = 0.0;
    string truck_id;
    string node_id;
    string station_id;
    vector<string> closed_edge_ids;
    vector<string> old_edge_ids;
    vector<string> new_edge_ids;
};

struct StStock {
    int charged = 0;
    int low = 0;
};

struct ChargerState {
    int slots = 1;
    double cm = 60.0;
    vector<double> slot_free;
    vector<pair<double, int>> batches; // (finish_time, count)
};

static void start_charging(ChargerState& ch, int count, double now) {
    if (ch.slot_free.empty()) ch.slot_free.push_back(0.0);
    for (int k = 0; k < count; ++k) {
        int idx = 0;
        double bestv = ch.slot_free[0];
        for (int i = 1; i < static_cast<int>(ch.slot_free.size()); ++i) {
            if (ch.slot_free[i] < bestv) { bestv = ch.slot_free[i]; idx = i; }
        }
        double start = max(now, ch.slot_free[idx]);
        double finish = start + ch.cm;
        ch.slot_free[idx] = finish;
        ch.batches.push_back({finish, 1});
    }
}

static double take_charged(ChargerState& ch, int count, double now, bool& ok) {
    ok = true;
    sort(ch.batches.begin(), ch.batches.end(),
         [](const pair<double, int>& a, const pair<double, int>& b) { return a.first < b.first; });
    int ready = 0;
    for (auto& b : ch.batches) if (b.first <= now + EPS) ready += b.second;
    double wait_until = now;
    if (ready < count) {
        int acc = 0;
        for (auto& b : ch.batches) {
            acc += b.second;
            if (acc >= count) { wait_until = max(now, b.first); break; }
        }
    }
    int remaining = count;
    vector<pair<double, int>> kept;
    for (auto& b : ch.batches) {
        if (remaining > 0 && b.first <= wait_until + EPS) {
            int take = min(b.second, remaining);
            remaining -= take;
            if (b.second - take > 0) kept.push_back({b.first, b.second - take});
        } else {
            kept.push_back(b);
        }
    }
    if (remaining > 0) { ok = false; return now; }
    ch.batches = kept;
    return wait_until;
}

static bool apply_stop(const CaseC& c, int truck_idx, const CStop& stop,
                       vector<StStock>& stock, vector<ChargerState>& cstate,
                       int& load_low, int& load_charged, double& minute, string& err) {
    int si = c.find_station(stop.sid);
    if (si >= 0) {
        if (stop.pl > stock[si].low) { err = "not enough low scooters"; return false; }
        if (stop.pc > stock[si].charged) { err = "not enough charged scooters"; return false; }
        if (stop.dc > load_charged) { err = "not enough charged load"; return false; }
        stock[si].low -= stop.pl;
        stock[si].charged -= stop.pc;
        load_low += stop.pl;
        load_charged += stop.pc - stop.dc;
        stock[si].charged += stop.dc;
    } else {
        int ci = c.find_charger(stop.sid);
        if (ci < 0) { err = "unknown station/charger"; return false; }
        if (stop.dl > load_low) { err = "not enough low load"; return false; }
        load_low -= stop.dl;
        start_charging(cstate[ci], stop.dl, minute);
        if (stop.pc > 0) {
            bool ok = false;
            double w = take_charged(cstate[ci], stop.pc, minute, ok);
            if (!ok) { err = "not enough scooters charging"; return false; }
            minute = w;
            load_charged += stop.pc;
        }
    }
    int cap = c.trucks[truck_idx].capacity;
    if (load_low + load_charged > cap) { err = "capacity exceeded"; return false; }
    return true;
}

// ===========================================================================
// Plan evaluation (replays a plan without edge_ids)
// ===========================================================================
struct Metrics {
    bool valid = false;
    string err;
    int unmet = 0;
    int low_left = 0;
    double makespan = 0.0;
    double distance = 0.0;
    double wait = 0.0; // total minutes vans spent waiting at depots
    bool complete = false;
};

static Metrics evaluate_plan(const CaseC& c, const vector<CPlan>& plan) {
    Metrics R;
    int nT = static_cast<int>(c.trucks.size());
    int nS = static_cast<int>(c.stations.size());
    int nC = static_cast<int>(c.chargers.size());
    int nE = static_cast<int>(c.edges.size());

    vector<const vector<CStop>*> pstops(nT, nullptr);
    for (const auto& p : plan) {
        int t = c.find_truck(p.truck_id);
        if (t >= 0) pstops[t] = &p.stops;
    }

    vector<StStock> stock(nS);
    for (int i = 0; i < nS; ++i) {
        stock[i].charged = c.stations[i].available - c.stations[i].low;
        stock[i].low = c.stations[i].low;
    }
    vector<ChargerState> cstate(nC);
    for (int i = 0; i < nC; ++i) {
        cstate[i].slots = c.chargers[i].slots;
        cstate[i].cm = c.chargers[i].charge_minutes;
        cstate[i].slot_free.assign(max(1, c.chargers[i].slots), 0.0);
    }

    struct St {
        int node = -1;
        int ll = 0, lc = 0;
        double dist = 0.0, minutes = 0.0;
        int si = 0;
        bool unserved = false;
    };
    vector<St> st(nT);
    for (int i = 0; i < nT; ++i) st[i].node = c.trucks[i].start_node_idx;

    vector<char> closed(nE, 0);
    PathCache cache;
    priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
    for (int i = 0; i < nT; ++i) pq.push({0.0, i});
    size_t ev = 0;

    while (!pq.empty()) {
        auto top = pq.top();
        pq.pop();
        double now = top.first;
        int t = top.second;
        while (ev < c.events.size() && c.events[ev].at_minute <= now + EPS) {
            for (int ei : c.events[ev].edge_idxs) if (ei >= 0 && ei < nE) closed[ei] = 1;
            ++ev;
            cache.clear();
        }
        St& s = st[t];
        s.minutes = now;
        const vector<CStop>* stops = pstops[t];
        if (!stops) continue;
        while (s.si < static_cast<int>(stops->size())) {
            const CStop& stop = (*stops)[s.si];
            int target = node_of(c, stop.sid);
            if (target < 0) { R.err = "unknown station"; return R; }
            PathResult pr = fastest_path(c, s.node, target, closed, cache);
            if (!pr.found) { s.unserved = true; break; }
            if (!pr.edge_idxs.empty()) {
                int ei = pr.edge_idxs[0];
                const Edge& e = c.edges[ei];
                if (e.from != s.node || closed[ei]) { R.err = "invalid or closed edge"; return R; }
                double arrival = now + e.travel_minutes;
                if (arrival > c.deadline_minutes + EPS) { R.err = "deadline exceeded"; return R; }
                s.dist += e.distance_km;
                s.node = e.to;
                pq.push({arrival, t});
                break;
            } else {
                string err;
                if (!apply_stop(c, t, stop, stock, cstate, s.ll, s.lc, now, err)) { R.err = err; return R; }
                s.minutes = now;
                s.si++;
                continue;
            }
        }
    }

    int unmet = 0, low_left = 0;
    for (int i = 0; i < nS; ++i) {
        unmet += max(0, c.stations[i].target - stock[i].charged);
        low_left += stock[i].low;
    }
    double mk = 0.0, dist = 0.0;
    bool loads_ok = true;
    for (int i = 0; i < nT; ++i) {
        mk = max(mk, st[i].minutes);
        dist += st[i].dist;
        if (st[i].ll != 0 || st[i].lc != 0) loads_ok = false;
        if (st[i].unserved) loads_ok = false;
    }
    R.valid = true;
    R.unmet = unmet;
    R.low_left = low_left;
    R.makespan = mk;
    R.distance = dist;
    R.complete = (unmet == 0 && low_left == 0 && loads_ok);
    return R;
}

// ===========================================================================
// Greedy planners (nearest-first, batched). Immediate = port of the Python
// greedy; deferred = "no-wait" variant that drops low scooters first and only
// picks up charged ones later (so vans spend less time waiting at depots).
// ===========================================================================
struct PlanState {
    const CaseC* c = nullptr;
    vector<int> pos;
    vector<double> ttime;
    vector<vector<CStop>> stops;
    vector<int> low_remaining, need, surplus;
    vector<char> empty_closed;
    PathCache cache;
};

static int earliest_van(PlanState& S) {
    int best = 0;
    for (int i = 1; i < static_cast<int>(S.ttime.size()); ++i) if (S.ttime[i] < S.ttime[best]) best = i;
    return best;
}

static bool go(PlanState& S, int tid, int to_node) {
    PathResult pr = fastest_path(*S.c, S.pos[tid], to_node, S.empty_closed, S.cache);
    if (!pr.found) return false;
    S.ttime[tid] += pr.minutes;
    S.pos[tid] = to_node;
    return true;
}

static string nearest(PlanState& S, int from_node, const vector<string>& cands) {
    string best;
    double bt = INF;
    for (const auto& sid : cands) {
        int n = node_of(*S.c, sid);
        if (n < 0) continue;
        PathResult pr = fastest_path(*S.c, from_node, n, S.empty_closed, S.cache);
        if (!pr.found) continue;
        if (pr.minutes < bt - 1e-12) { bt = pr.minutes; best = sid; }
    }
    return best;
}

static int collect(PlanState& S, int tid, vector<int>& pool, int action, int maxload = -1) {
    int cap = S.c->trucks[tid].capacity;
    if (maxload >= 0) cap = min(cap, maxload);
    int load = 0;
    while (load < cap) {
        vector<string> srcs;
        for (int i = 0; i < static_cast<int>(S.c->stations.size()); ++i) if (pool[i] > 0) srcs.push_back(S.c->stations[i].id);
        if (srcs.empty()) break;
        string sid = nearest(S, S.pos[tid], srcs);
        if (sid.empty()) break;
        int si = S.c->find_station(sid);
        int take = min(cap - load, pool[si]);
        if (take <= 0) break;
        if (!go(S, tid, node_of(*S.c, sid))) break;
        CStop st;
        st.sid = sid;
        if (action == PL) st.pl = take; else st.pc = take;
        S.stops[tid].push_back(st);
        pool[si] -= take;
        load += take;
    }
    return load;
}

static void deliver(PlanState& S, int tid, int count) {
    while (count > 0) {
        vector<string> recv;
        for (int i = 0; i < static_cast<int>(S.c->stations.size()); ++i) if (S.need[i] > 0) recv.push_back(S.c->stations[i].id);
        if (recv.empty()) break;
        string rid = nearest(S, S.pos[tid], recv);
        if (rid.empty()) break;
        int ri = S.c->find_station(rid);
        int take = min(count, S.need[ri]);
        if (take <= 0) break;
        if (!go(S, tid, node_of(*S.c, rid))) break;
        CStop st;
        st.sid = rid;
        st.dc = take;
        S.stops[tid].push_back(st);
        S.need[ri] -= take;
        count -= take;
    }
}

static vector<CPlan> plan_greedy(const CaseC& c, bool deferred) {
    PlanState S;
    S.c = &c;
    int nT = static_cast<int>(c.trucks.size());
    int nS = static_cast<int>(c.stations.size());
    S.pos.resize(nT);
    S.ttime.assign(nT, 0.0);
    S.stops.resize(nT);
    S.empty_closed.assign(c.edges.size(), 0);
    for (int i = 0; i < nT; ++i) S.pos[i] = c.trucks[i].start_node_idx;
    S.low_remaining.resize(nS);
    S.need.resize(nS);
    S.surplus.resize(nS);
    for (int i = 0; i < nS; ++i) {
        int ch = c.stations[i].available - c.stations[i].low;
        S.low_remaining[i] = c.stations[i].low;
        S.need[i] = max(0, c.stations[i].target - ch);
        S.surplus[i] = max(0, ch - c.stations[i].target);
    }
    vector<string> charger_ids;
    for (const auto& ch : c.chargers) charger_ids.push_back(ch.id);
    vector<int> pending(c.chargers.size(), 0);

    // Phase 1: collect low scooters and drop them to charge.
    while (true) {
        bool any = false;
        for (int x : S.low_remaining) if (x > 0) { any = true; break; }
        if (!any) break;
        int tid = earliest_van(S);
        int load = collect(S, tid, S.low_remaining, PL);
        if (load == 0) break;
        string cid = nearest(S, S.pos[tid], charger_ids);
        if (cid.empty()) break;
        if (!go(S, tid, node_of(c, cid))) break;
        CStop st;
        st.sid = cid;
        st.dl = load;
        S.stops[tid].push_back(st);
        if (deferred) {
            pending[c.find_charger(cid)] += load;
        } else {
            CStop s2;
            s2.sid = cid;
            s2.pc = load;
            S.stops[tid].push_back(s2);
            deliver(S, tid, load);
        }
    }

    if (deferred) {
        // Phase 2a: move already-charged surplus to stations in deficit.
        while (true) {
            bool any = false;
            for (int x : S.surplus) if (x > 0) { any = true; break; }
            if (!any) break;
            int tid = earliest_van(S);
            int load = collect(S, tid, S.surplus, PC);
            if (load == 0) break;
            deliver(S, tid, load);
        }
        // Phase 2b: pick up charged scooters and deliver to deficits.
        while (true) {
            bool any = false;
            for (int x : pending) if (x > 0) { any = true; break; }
            if (!any) break;
            int tid = earliest_van(S);
            vector<string> cs;
            for (int i = 0; i < static_cast<int>(pending.size()); ++i) if (pending[i] > 0) cs.push_back(c.chargers[i].id);
            string cid = nearest(S, S.pos[tid], cs);
            if (cid.empty()) break;
            int ci = c.find_charger(cid);
            int take = min(c.trucks[tid].capacity, pending[ci]);
            if (take <= 0) break;
            if (!go(S, tid, node_of(c, cid))) break;
            CStop st;
            st.sid = cid;
            st.pc = take;
            S.stops[tid].push_back(st);
            pending[ci] -= take;
            deliver(S, tid, take);
        }
    } else {
        // Move already-charged surplus to deficits.
        while (true) {
            bool any = false;
            for (int x : S.surplus) if (x > 0) { any = true; break; }
            if (!any) break;
            int tid = earliest_van(S);
            int load = collect(S, tid, S.surplus, PC);
            if (load == 0) break;
            deliver(S, tid, load);
        }
    }

    vector<CPlan> plan(nT);
    for (int i = 0; i < nT; ++i) {
        plan[i].truck_id = c.trucks[i].id;
        plan[i].stops = move(S.stops[i]);
    }
    return plan;
}

// ---------------------------------------------------------------------------
// No-wait planner (interleaved, readiness-aware).
//
// The `immediate` greedy parks a van at the depot while its scooters charge;
// the `deferred` greedy batches all drops before all pickups. Neither interleaves
// a single van's drop_low with other useful work. This planner assigns one
// *atomic* action at a time to the earliest van and always prefers actions that
// need no waiting:
//   A) collect low scooters -> drop at a depot (feeds the charging pipeline);
//   B) move already-charged surplus to stations in deficit;
//   C) pick up charged scooters that are ready by the projected arrival time;
//   D) only as a last resort, pick up charged scooters and wait for them.
// Because a drop and its pickup happen in different iterations, a van that has
// just dropped its scooters is immediately given other work and returns for the
// charged ones once they are ready -> no idle time between drop_low/pickup_charged.
// ---------------------------------------------------------------------------
static vector<CPlan> plan_nowait(const CaseC& c) {
    PlanState S;
    S.c = &c;
    int nT = static_cast<int>(c.trucks.size());
    int nS = static_cast<int>(c.stations.size());
    int nC = static_cast<int>(c.chargers.size());
    S.pos.resize(nT);
    S.ttime.assign(nT, 0.0);
    S.stops.resize(nT);
    S.empty_closed.assign(c.edges.size(), 0);
    for (int i = 0; i < nT; ++i) S.pos[i] = c.trucks[i].start_node_idx;
    S.low_remaining.resize(nS);
    S.need.resize(nS);
    S.surplus.resize(nS);
    for (int i = 0; i < nS; ++i) {
        int ch = c.stations[i].available - c.stations[i].low;
        S.low_remaining[i] = c.stations[i].low;
        S.need[i] = max(0, c.stations[i].target - ch);
        S.surplus[i] = max(0, ch - c.stations[i].target);
    }
    vector<string> charger_ids;
    for (const auto& ch : c.chargers) charger_ids.push_back(ch.id);

    // Readiness queue per depot: (finish_time, count) batches of scooters that
    // have been dropped and are charging (mirrors ChargerState.start_charging).
    vector<int> pending(nC, 0);
    vector<ChargerState> csim(nC);
    for (int i = 0; i < nC; ++i) {
        csim[i].slots = c.chargers[i].slots;
        csim[i].cm = c.chargers[i].charge_minutes;
        csim[i].slot_free.assign(max(1, c.chargers[i].slots), 0.0);
    }

    auto total = [](const vector<int>& v) { int s = 0; for (int x : v) s += x; return s; };
    auto ready_at = [&](int ci, double at) {
        int r = 0;
        for (const auto& b : csim[ci].batches) if (b.first <= at + EPS) r += b.second;
        return r;
    };

    for (int guard = 0; guard < 200000; ++guard) {
        int low_tot = total(S.low_remaining);
        int surp_tot = total(S.surplus);
        int pend_tot = total(pending);
        int need_tot = total(S.need);
        if (low_tot == 0 && surp_tot == 0 && pend_tot == 0) break;
        int tid = earliest_van(S);
        bool progressed = false;

        // Tier A: collect low scooters and drop them at the nearest depot.
        if (low_tot > 0) {
            string cid = nearest(S, S.pos[tid], charger_ids);
            if (!cid.empty()) {
                int load = collect(S, tid, S.low_remaining, PL);
                if (load > 0 && go(S, tid, node_of(c, cid))) {
                    CStop st; st.sid = cid; st.dl = load;
                    S.stops[tid].push_back(st);
                    int ci = c.find_charger(cid);
                    start_charging(csim[ci], load, S.ttime[tid]);
                    pending[ci] += load;
                    progressed = true;
                }
            }
            if (progressed) continue;
        }

        // Tier B: move already-charged surplus to stations in deficit.
        if (surp_tot > 0 && need_tot > 0) {
            int load = collect(S, tid, S.surplus, PC, need_tot);
            if (load > 0) {
                deliver(S, tid, min(load, need_tot));
                progressed = true;
            }
            if (progressed) continue;
        }

        // Tier C: pick up charged scooters that are ready on arrival (no wait).
        if (pend_tot > 0 && need_tot > 0) {
            int bestci = -1; double bestMin = INF; int bestTake = 0;
            for (int ci = 0; ci < nC; ++ci) {
                if (pending[ci] <= 0) continue;
                PathResult pr = fastest_path(c, S.pos[tid], c.chargers[ci].node_idx, S.empty_closed, S.cache);
                if (!pr.found) continue;
                double arr = S.ttime[tid] + pr.minutes;
                int rc = ready_at(ci, arr);
                if (rc <= 0) continue;
                int take = min(min(c.trucks[tid].capacity, pending[ci]), min(rc, need_tot));
                if (take <= 0) continue;
                if (pr.minutes < bestMin - 1e-12) { bestMin = pr.minutes; bestci = ci; bestTake = take; }
            }
            if (bestci >= 0 && bestTake > 0) {
                string cid = c.chargers[bestci].id;
                if (go(S, tid, node_of(c, cid))) {
                    CStop st; st.sid = cid; st.pc = bestTake;
                    S.stops[tid].push_back(st);
                    bool ok = false;
                    take_charged(csim[bestci], bestTake, S.ttime[tid], ok);
                    pending[bestci] -= bestTake;
                    deliver(S, tid, bestTake);
                    progressed = true;
                }
            }
            if (progressed) continue;
        }

        // Tier D: last resort — pick up charged scooters and wait for them.
        if (pend_tot > 0 && need_tot > 0) {
            vector<string> cs;
            for (int i = 0; i < nC; ++i) if (pending[i] > 0) cs.push_back(c.chargers[i].id);
            string cid = nearest(S, S.pos[tid], cs);
            if (!cid.empty()) {
                int ci = c.find_charger(cid);
                int take = min(min(c.trucks[tid].capacity, pending[ci]), need_tot);
                if (take > 0 && go(S, tid, node_of(c, cid))) {
                    CStop st; st.sid = cid; st.pc = take;
                    S.stops[tid].push_back(st);
                    bool ok = false;
                    double w = take_charged(csim[ci], take, S.ttime[tid], ok);
                    if (ok) S.ttime[tid] = w;
                    pending[ci] -= take;
                    deliver(S, tid, take);
                    progressed = true;
                }
            }
        }

        if (!progressed) break;
    }

    vector<CPlan> plan(nT);
    for (int i = 0; i < nT; ++i) {
        plan[i].truck_id = c.trucks[i].id;
        plan[i].stops = move(S.stops[i]);
    }
    return plan;
}

// ===========================================================================
// Self-contained jobs (extract from a plan / rebuild a plan)
// ===========================================================================
typedef vector<vector<CStop>> JobList;               // jobs of one truck
typedef vector<JobList> Assignment;                  // per-truck jobs

static Assignment extract_jobs(const CaseC& c, const vector<CPlan>& plan) {
    int nT = static_cast<int>(c.trucks.size());
    Assignment assign(nT);
    for (const auto& p : plan) {
        int t = c.find_truck(p.truck_id);
        if (t < 0) continue;
        int ll = 0, lc = 0;
        vector<CStop> job;
        for (const auto& st : p.stops) {
            job.push_back(st);
            if (c.find_station(st.sid) >= 0) {
                ll += st.pl;
                lc += st.pc - st.dc;
            } else {
                ll -= st.dl;
                lc += st.pc;
            }
            if (ll == 0 && lc == 0) { assign[t].push_back(job); job.clear(); }
        }
        if (!job.empty()) assign[t].push_back(job);
    }
    return assign;
}

static vector<CPlan> build_plan(const CaseC& c, const Assignment& assign) {
    int nT = static_cast<int>(c.trucks.size());
    vector<CPlan> plan(nT);
    for (int i = 0; i < nT; ++i) {
        plan[i].truck_id = c.trucks[i].id;
        for (const auto& job : assign[i]) for (const auto& st : job) plan[i].stops.push_back(st);
    }
    return plan;
}

static bool pareto_better(const Metrics& cand, const Metrics& best) {
    if (!cand.complete) return false;
    bool dok = cand.distance <= best.distance + 1e-9;
    bool mok = cand.makespan <= best.makespan + 1e-9;
    bool db = cand.distance < best.distance - 1e-9;
    bool mb = cand.makespan < best.makespan - 1e-9;
    return dok && mok && (db || mb);
}

// Objective from the task brief (slide 23): minimise total distance,
// makespan as tie-breaker. Only complete (valid) candidates are accepted.
static bool dist_better(const Metrics& cand, const Metrics& best) {
    if (!cand.complete) return false;
    if (cand.distance < best.distance - 1e-9) return true;
    if (cand.distance > best.distance + 1e-9) return false;
    return cand.makespan < best.makespan - 1e-9;
}

// Forward declaration: the dynamic simulation is the ground truth for metrics
// (it reproduces exactly what the reference evaluator replays).
static vector<CRouteOut> simulate_charging(const CaseC& c, const vector<CPlan>& plan,
                                           vector<RerouteLog>& log, Metrics* mout);

static Metrics simulate_metrics(const CaseC& c, const vector<CPlan>& plan) {
    vector<RerouteLog> tmp;
    Metrics m;
    simulate_charging(c, plan, tmp, &m);
    return m;
}

// ===========================================================================
// Search objective (selectable on the command line)
// ===========================================================================
enum Obj { OBJ_DISTANCE = 0, OBJ_MAKESPAN = 1, OBJ_PARETO = 2, OBJ_BALANCED = 3, OBJ_NOWAIT = 4 };

static Obj parse_obj(const string& s) {
    if (s == "nowait") return OBJ_NOWAIT;
    if (s == "makespan") return OBJ_MAKESPAN;
    if (s == "pareto") return OBJ_PARETO;
    if (s == "balanced") return OBJ_BALANCED;
    return OBJ_DISTANCE;
}

static const char* obj_name(Obj o) {
    switch (o) {
        case OBJ_NOWAIT: return "nowait";
        case OBJ_MAKESPAN: return "makespan";
        case OBJ_PARETO: return "pareto";
        case OBJ_BALANCED: return "balanced";
        default: return "distance";
    }
}

// Scalarised objective. `nowait` is lexicographic on the idle time spent waiting
// at depots (minimise waiting first, then distance); `distance` and `makespan`
// are lexicographic (slide 23 minimises distance with makespan as tie-breaker);
// `balanced` trades one kilometre for one minute; `pareto` behaves like
// `balanced` and the seed is additionally chosen from the Pareto front.
static double objective_value(const Metrics& m, Obj obj) {
    if (!m.complete) return INF;
    switch (obj) {
        case OBJ_NOWAIT: return m.wait * 1e6 + m.distance;
        case OBJ_MAKESPAN: return m.makespan * 1e6 + m.distance;
        case OBJ_BALANCED:
        case OBJ_PARETO: return m.distance + m.makespan;
        case OBJ_DISTANCE:
        default: return m.distance * 1e6 + m.makespan;
    }
}

// Acceptance test for the search: `pareto` keeps only non-dominated moves
// (neither metric worse, at least one strictly better); the scalarised modes use
// the objective value.
static bool accept_better(const Metrics& cand, const Metrics& best, Obj obj) {
    if (!cand.complete) return false;
    if (obj == OBJ_PARETO) return pareto_better(cand, best);
    return objective_value(cand, obj) < objective_value(best, obj) - 1e-9;
}

// Stable hash of a self-contained job (used as the tabu attribute).
static long long hash_job(const vector<CStop>& job) {
    long long h = 1469598103934665603LL;
    for (const auto& st : job) {
        for (char ch : st.sid) { h ^= static_cast<unsigned char>(ch); h *= 1099511628211LL; }
        h ^= st.pl; h *= 1099511628211LL;
        h ^= st.dl; h *= 1099511628211LL;
        h ^= st.pc; h *= 1099511628211LL;
        h ^= st.dc; h *= 1099511628211LL;
    }
    return h;
}

// ===========================================================================
// Tabu search over self-contained "jobs" (course-approved metaheuristic)
//
// Neighbourhood: relocate a job to any position in any van, and swap two jobs
// (same or different vans). Tabu search forbids recently-moved jobs for a short
// tenure, which lets it escape the local optima that plain hill climbing stalls
// on; an aspiration criterion still accepts a tabu move that improves the
// global best. Only complete (valid) candidates are ever accepted, and the best
// plan found is always kept, so the result is never worse than the seed.
// ===========================================================================
static void tabu_search(const CaseC& c, vector<CPlan>& best, Metrics& bestm, Obj obj,
                        int max_iters = 300, double time_budget_s = 2.0, int stagnation = 120) {
    int nT = static_cast<int>(c.trucks.size());
    Assignment cur = extract_jobs(c, best);
    vector<CPlan> curPlan = best;
    Metrics curM = bestm;
    // Ranking objective for neighbour selection. `pareto` ranks by the balanced
    // scalar but only accepts non-dominated global improvements (see below).
    Obj rankObj = (obj == OBJ_PARETO) ? OBJ_BALANCED : obj;
    double globalF = objective_value(bestm, rankObj);

    unordered_map<long long, int> tabu;
    int tenure = 4 + (nT > 1 ? nT : 2);
    int no_improve = 0;
    auto t0 = chrono::steady_clock::now();

    for (int it = 0; it < max_iters; ++it) {
        if (chrono::duration<double>(chrono::steady_clock::now() - t0).count() > time_budget_s) break;
        if (no_improve > stagnation) break;

        double bestCandF = INF;   // scalar value of the chosen neighbour
        double bestSel = INF;     // selection key (dominating moves win for pareto)
        Assignment bestCand;
        vector<CPlan> bestCandPlan;
        Metrics bestCandM;
        vector<long long> bestKeys;
        bool found = false;

        auto consider = [&](Assignment cand, const vector<long long>& keys) {
            vector<CPlan> plan = build_plan(c, cand);
            Metrics m = simulate_metrics(c, plan);
            if (!m.complete) return;
            double f = objective_value(m, rankObj);
            bool is_tabu = false;
            for (long long k : keys) {
                auto tk = tabu.find(k);
                if (tk != tabu.end() && tk->second > it) { is_tabu = true; break; }
            }
            bool aspiration = f < globalF - 1e-9;
            if (is_tabu && !aspiration) return;
            // For `pareto`, strongly prefer neighbours that improve the front
            // (greedy descent along the Pareto front); otherwise rank by scalar.
            bool dom = (obj == OBJ_PARETO) && pareto_better(m, bestm);
            double sel = dom ? (f - 1e12) : f;
            if (sel < bestSel - 1e-9) {
                bestSel = sel;
                bestCandF = f;
                bestCand = move(cand);
                bestCandPlan = move(plan);
                bestCandM = m;
                bestKeys = keys;
                found = true;
            }
        };

        // 1) relocate a job to another van / reorder it within its own van.
        for (int src = 0; src < nT; ++src) {
            for (int ji = 0; ji < static_cast<int>(cur[src].size()); ++ji) {
                vector<CStop> job = cur[src][ji];
                long long key = hash_job(job);
                for (int dst = 0; dst < nT; ++dst) {
                    if (dst == src) {
                        int m = static_cast<int>(cur[src].size());
                        for (int pos = 0; pos < m; ++pos) {
                            if (pos == ji) continue;
                            Assignment cand = cur;
                            cand[src].erase(cand[src].begin() + ji);
                            cand[src].insert(cand[src].begin() + pos, job);
                            consider(move(cand), {key});
                        }
                    } else {
                        int m = static_cast<int>(cur[dst].size());
                        for (int pos = 0; pos <= m; ++pos) {
                            Assignment cand = cur;
                            cand[src].erase(cand[src].begin() + ji);
                            cand[dst].insert(cand[dst].begin() + pos, job);
                            consider(move(cand), {key});
                        }
                    }
                }
            }
        }

        // 2) swap two jobs (same or different vans).
        for (int a = 0; a < nT; ++a) {
            for (int i = 0; i < static_cast<int>(cur[a].size()); ++i) {
                for (int b = a; b < nT; ++b) {
                    for (int j = (b == a ? i + 1 : 0); j < static_cast<int>(cur[b].size()); ++j) {
                        Assignment cand = cur;
                        swap(cand[a][i], cand[b][j]);
                        consider(move(cand), {hash_job(cur[a][i]), hash_job(cur[b][j])});
                    }
                }
            }
        }

        if (!found) break;
        cur = move(bestCand);
        curPlan = move(bestCandPlan);
        curM = bestCandM;
        for (long long k : bestKeys) tabu[k] = it + tenure;
        if (accept_better(curM, bestm, obj)) {
            globalF = bestCandF;
            best = curPlan;
            bestm = curM;
            no_improve = 0;
        } else {
            ++no_improve;
        }
    }
}

// ===========================================================================
// Dynamic simulation: attach edge_ids and log re-planning events
// ===========================================================================
static vector<CRouteOut> simulate_charging(const CaseC& c, const vector<CPlan>& plan,
                                           vector<RerouteLog>& log, Metrics* mout) {
    int nT = static_cast<int>(c.trucks.size());
    int nS = static_cast<int>(c.stations.size());
    int nC = static_cast<int>(c.chargers.size());
    int nE = static_cast<int>(c.edges.size());

    vector<const vector<CStop>*> pstops(nT, nullptr);
    for (const auto& p : plan) {
        int t = c.find_truck(p.truck_id);
        if (t >= 0) pstops[t] = &p.stops;
    }

    vector<StStock> stock(nS);
    for (int i = 0; i < nS; ++i) {
        stock[i].charged = c.stations[i].available - c.stations[i].low;
        stock[i].low = c.stations[i].low;
    }
    vector<ChargerState> cstate(nC);
    for (int i = 0; i < nC; ++i) {
        cstate[i].slots = c.chargers[i].slots;
        cstate[i].cm = c.chargers[i].charge_minutes;
        cstate[i].slot_free.assign(max(1, c.chargers[i].slots), 0.0);
    }

    struct SV {
        int node = -1;
        double time = 0.0;
        double dist = 0.0;
        double wait = 0.0;
        int ll = 0, lc = 0;
        int si = 0;
        vector<int> path;
        int pp = 0;
        vector<string> leg;
        CRouteOut out;
        bool unserved = false;
    };
    vector<SV> vans(nT);
    for (int i = 0; i < nT; ++i) {
        vans[i].node = c.trucks[i].start_node_idx;
        vans[i].out.truck_id = c.trucks[i].id;
    }

    vector<char> closed(nE, 0);
    size_t ev = 0;
    priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
    for (int i = 0; i < nT; ++i) {
        if (pstops[i] && !pstops[i]->empty()) pq.push({0.0, i});
    }

    while (!pq.empty()) {
        auto top = pq.top();
        pq.pop();
        double now = top.first;
        int t = top.second;
        while (ev < c.events.size() && c.events[ev].at_minute <= now + EPS) {
            for (int ei : c.events[ev].edge_idxs) if (ei >= 0 && ei < nE) closed[ei] = 1;
            ++ev;
        }
        SV& v = vans[t];
        v.time = now;
        const vector<CStop>* stops = pstops[t];
        if (!stops) continue;

        // Inner loop mirrors the reference evaluator: stops are applied without
        // re-checking events, so the closed set stays as it was at pop time.
        // A road that closes after a charging wait is therefore not avoided on
        // the very next leg (this is exactly how the evaluator replays it).
        while (v.si < static_cast<int>(stops->size())) {
            const CStop& stop = (*stops)[v.si];
            int tgt = node_of(c, stop.sid);

            if (v.pp < static_cast<int>(v.path.size())) {
                int ei = v.path[v.pp];
                if (ei >= 0 && ei < nE && closed[ei]) {
                    PathResult pr = compute_path_dyn(c, v.node, tgt, v.time, closed);
                    RerouteLog rl;
                    rl.at_minute = v.time;
                    rl.truck_id = c.trucks[t].id;
                    rl.node_id = c.nodes[v.node].id;
                    rl.station_id = stop.sid;
                    for (int k = v.pp; k < static_cast<int>(v.path.size()); ++k) {
                        int oei = v.path[k];
                        if (oei >= 0 && oei < nE && closed[oei]) rl.closed_edge_ids.push_back(c.edges[oei].id);
                        if (oei >= 0 && oei < nE) rl.old_edge_ids.push_back(c.edges[oei].id);
                    }
                    if (pr.found) for (int oei : pr.edge_idxs) rl.new_edge_ids.push_back(c.edges[oei].id);
                    log.push_back(rl);
                    if (pr.found) { v.path = pr.edge_idxs; v.pp = 0; }
                    else { v.path.clear(); v.pp = 0; v.unserved = true; break; }
                    continue;
                }
                if (ei < 0 || ei >= nE) { v.pp++; continue; }
                const Edge& e = c.edges[ei];
                v.time += e.travel_minutes;
                v.dist += e.distance_km;
                v.node = e.to;
                v.leg.push_back(e.id);
                v.pp++;
                pq.push({v.time, t});
                break; // re-pop before the next edge (events may fire)
            }

            // No planned edges left for this leg.
            if (v.node != tgt) {
                PathResult pr = compute_path_dyn(c, v.node, tgt, v.time, closed);
                if (!pr.found) { v.unserved = true; break; }
                v.path = pr.edge_idxs;
                v.pp = 0;
                continue;
            }

            // Arrived at the stop: apply the action (may include a charging wait).
            string err;
            double minute = v.time;
            int ll = v.ll, lc = v.lc;
            double arrive = v.time;
            if (!apply_stop(c, t, stop, stock, cstate, ll, lc, minute, err)) { v.unserved = true; break; }
            v.wait += max(0.0, minute - arrive); // idle time spent waiting for charge
            v.ll = ll;
            v.lc = lc;
            v.time = minute;
            CStopOut so;
            so.sid = stop.sid;
            so.pl = stop.pl;
            so.dl = stop.dl;
            so.pc = stop.pc;
            so.dc = stop.dc;
            so.edge_ids = v.leg;
            v.out.stops.push_back(so);
            v.leg.clear();
            v.si++;
            v.path.clear();
            v.pp = 0;
        }
    }

    if (mout) {
        double sd = 0.0, sm = 0.0, swait = 0.0;
        int un = 0;
        bool loads_ok = true;
        for (int i = 0; i < nT; ++i) {
            sd += vans[i].dist;
            sm = max(sm, vans[i].time);
            swait += vans[i].wait;
            if (vans[i].unserved) ++un;
            if (vans[i].ll != 0 || vans[i].lc != 0) loads_ok = false;
        }
        int unmet = 0, low_left = 0;
        for (int i = 0; i < nS; ++i) {
            unmet += max(0, c.stations[i].target - stock[i].charged);
            low_left += stock[i].low;
        }
        mout->valid = true;
        mout->unmet = unmet;
        mout->low_left = low_left;
        mout->makespan = sm;
        mout->distance = sd;
        mout->wait = swait;
        mout->complete = (unmet == 0 && low_left == 0 && loads_ok && un == 0);
    }

    vector<CRouteOut> out;
    for (int i = 0; i < nT; ++i) {
        if (!vans[i].out.stops.empty()) out.push_back(move(vans[i].out));
    }
    return out;
}

// ===========================================================================
// File I/O
// ===========================================================================
static bool read_entire_file(const char* path, string& out) {
    FILE* fp = fopen(path, "rb");
    if (!fp) return false;
    if (fseek(fp, 0, SEEK_END) != 0) { fclose(fp); return false; }
    long sz = ftell(fp);
    if (sz < 0) { fclose(fp); return false; }
    rewind(fp);
    out.resize(static_cast<size_t>(sz));
    if (sz > 0) {
        size_t got = fread(&out[0], 1, static_cast<size_t>(sz), fp);
        out.resize(got);
    }
    fclose(fp);
    return true;
}

static bool load_case(const string& path, CaseC& c) {
    string content;
    if (!read_entire_file(path.c_str(), content)) {
        fprintf(stderr, "Cannot open case: %s\n", path.c_str());
        return false;
    }
    JStore st;
    JReader rd(content, st);
    int root = rd.read_val();
    if (!st.ok || root < 0) {
        fprintf(stderr, "JSON error: %s\n", st.err.c_str());
        return false;
    }

    c.id = st.as_str(st.get_field(root, "id"));
    c.period = st.as_str(st.get_field(root, "period"), "morning");
    c.deadline_minutes = st.as_double(st.get_field(root, "deadline_minutes"), 180.0);

    int nodes_f = st.get_field(root, "nodes");
    if (nodes_f >= 0 && st.vals[nodes_f].kind == 4) {
        int s_idx = st.vals[nodes_f].start;
        int e_idx = s_idx + st.vals[nodes_f].count;
        for (int idx = s_idx; idx < e_idx; ++idx) {
            int ni = st.arr_items[idx];
            Node nd;
            nd.idx = static_cast<int>(c.nodes.size());
            nd.id = st.as_str(st.get_field(ni, "id"));
            int xi = st.get_field(ni, "x_km");
            int yi = st.get_field(ni, "y_km");
            if (xi >= 0 && yi >= 0) {
                nd.x_km = st.as_double(xi);
                nd.y_km = st.as_double(yi);
                nd.has_coords = true;
            }
            c.nodes.push_back(move(nd));
        }
    }
    c.adj.resize(c.nodes.size());

    int edges_f = st.get_field(root, "edges");
    if (edges_f >= 0 && st.vals[edges_f].kind == 4) {
        int s_idx = st.vals[edges_f].start;
        int e_idx = s_idx + st.vals[edges_f].count;
        for (int idx = s_idx; idx < e_idx; ++idx) {
            int ei = st.arr_items[idx];
            Edge e;
            e.idx = static_cast<int>(c.edges.size());
            e.id = st.as_str(st.get_field(ei, "id"));
            string fr = st.as_str(st.get_field(ei, "from"));
            string to = st.as_str(st.get_field(ei, "to"));
            e.from = c.find_node(fr);
            e.to = c.find_node(to);
            if (e.from < 0 || e.to < 0) {
                fprintf(stderr, "Bad edge nodes: %s\n", e.id.c_str());
                return false;
            }
            e.distance_km = st.as_double(st.get_field(ei, "distance_km"), 0.0);
            int tm_f = st.get_field(ei, "travel_minutes");
            int pm_f = st.get_field(tm_f, c.period);
            e.travel_minutes = st.as_double(pm_f, 1.0);
            c.adj[e.from].push_back(e.idx);
            c.edges.push_back(move(e));
        }
    }

    int events_f = st.get_field(root, "events");
    if (events_f >= 0 && st.vals[events_f].kind == 4) {
        int s_idx = st.vals[events_f].start;
        int e_idx = s_idx + st.vals[events_f].count;
        for (int idx = s_idx; idx < e_idx; ++idx) {
            int evi = st.arr_items[idx];
            Event ev;
            ev.at_minute = st.as_double(st.get_field(evi, "at_minute"), 1e18);
            int eids_f = st.get_field(evi, "edge_ids");
            if (eids_f >= 0 && st.vals[eids_f].kind == 4) {
                int es = st.vals[eids_f].start;
                int ee = es + st.vals[eids_f].count;
                for (int j = es; j < ee; ++j) {
                    string eid = st.as_str(st.arr_items[j]);
                    int e_idx_found = c.find_edge(eid);
                    if (e_idx_found >= 0) {
                        c.edges[e_idx_found].close_at = min(c.edges[e_idx_found].close_at, ev.at_minute);
                        ev.edge_idxs.push_back(e_idx_found);
                    }
                }
            }
            c.events.push_back(move(ev));
        }
        sort(c.events.begin(), c.events.end(),
             [](const Event& a, const Event& b) { return a.at_minute < b.at_minute; });
    }

    int stations_f = st.get_field(root, "stations");
    if (stations_f >= 0 && st.vals[stations_f].kind == 4) {
        int s_idx = st.vals[stations_f].start;
        int e_idx = s_idx + st.vals[stations_f].count;
        for (int idx = s_idx; idx < e_idx; ++idx) {
            int si = st.arr_items[idx];
            Station s;
            s.idx = static_cast<int>(c.stations.size());
            s.id = st.as_str(st.get_field(si, "id"));
            string nid = st.as_str(st.get_field(si, "node_id"));
            s.node_idx = c.find_node(nid);
            if (s.node_idx < 0) {
                fprintf(stderr, "Bad station node: %s\n", s.id.c_str());
                return false;
            }
            s.available = st.as_int(st.get_field(si, "available"), 0);
            s.target = st.as_int(st.get_field(si, "target"), 0);
            s.low = st.as_int(st.get_field(si, "low"), 0);
            c.stations.push_back(move(s));
        }
    }

    int chargers_f = st.get_field(root, "charging_stations");
    if (chargers_f >= 0 && st.vals[chargers_f].kind == 4) {
        int s_idx = st.vals[chargers_f].start;
        int e_idx = s_idx + st.vals[chargers_f].count;
        for (int idx = s_idx; idx < e_idx; ++idx) {
            int ci = st.arr_items[idx];
            Charger ch;
            ch.idx = static_cast<int>(c.chargers.size());
            ch.id = st.as_str(st.get_field(ci, "id"));
            string nid = st.as_str(st.get_field(ci, "node_id"));
            ch.node_idx = c.find_node(nid);
            if (ch.node_idx < 0) {
                fprintf(stderr, "Bad charger node: %s\n", ch.id.c_str());
                return false;
            }
            ch.slots = st.as_int(st.get_field(ci, "slots"), 1);
            ch.charge_minutes = st.as_double(st.get_field(ci, "charge_minutes"), 60.0);
            c.chargers.push_back(move(ch));
        }
    }

    int trucks_f = st.get_field(root, "trucks");
    if (trucks_f >= 0 && st.vals[trucks_f].kind == 4) {
        int s_idx = st.vals[trucks_f].start;
        int e_idx = s_idx + st.vals[trucks_f].count;
        for (int idx = s_idx; idx < e_idx; ++idx) {
            int ti = st.arr_items[idx];
            Truck t;
            t.idx = static_cast<int>(c.trucks.size());
            t.id = st.as_str(st.get_field(ti, "id"));
            string nid = st.as_str(st.get_field(ti, "start_node_id"));
            t.start_node_idx = c.find_node(nid);
            if (t.start_node_idx < 0) {
                fprintf(stderr, "Bad truck node: %s\n", t.id.c_str());
                return false;
            }
            t.capacity = st.as_int(st.get_field(ti, "capacity"), 10);
            t.initial_load = st.as_int(st.get_field(ti, "initial_load"), 0);
            c.trucks.push_back(move(t));
        }
    }

    return true;
}

static bool write_solution(const string& path, const vector<CRouteOut>& routes) {
    FILE* fp = fopen(path.c_str(), "wb");
    if (!fp) {
        fprintf(stderr, "Cannot write output: %s\n", path.c_str());
        return false;
    }
    string buf = "{\n  \"routes\": [\n";
    for (size_t i = 0; i < routes.size(); ++i) {
        buf += "    {\n      \"truck_id\": \"" + routes[i].truck_id + "\",\n      \"stops\": [\n";
        for (size_t j = 0; j < routes[i].stops.size(); ++j) {
            const CStopOut& st = routes[i].stops[j];
            buf += "        {\"station_id\": \"" + st.sid + "\"";
            if (st.pl > 0) buf += ", \"pickup_low\": " + to_string(st.pl);
            if (st.dl > 0) buf += ", \"drop_low\": " + to_string(st.dl);
            if (st.pc > 0) buf += ", \"pickup_charged\": " + to_string(st.pc);
            if (st.dc > 0) buf += ", \"drop_charged\": " + to_string(st.dc);
            buf += ", \"edge_ids\": [";
            for (size_t k = 0; k < st.edge_ids.size(); ++k) {
                buf += "\"" + st.edge_ids[k] + "\"";
                if (k + 1 < st.edge_ids.size()) buf += ", ";
            }
            buf += "]}";
            if (j + 1 < routes[i].stops.size()) buf += ",";
            buf += "\n";
        }
        buf += "      ]\n    }";
        if (i + 1 < routes.size()) buf += ",";
        buf += "\n";
    }
    buf += "  ]\n}\n";
    if (!buf.empty()) fwrite(buf.data(), 1, buf.size(), fp);
    fclose(fp);
    return true;
}

static string reroute_path_for(const string& sol_path) {
    size_t dot = sol_path.rfind(".json");
    if (dot == string::npos) return sol_path + ".reroutes.json";
    return sol_path.substr(0, dot) + ".reroutes.json";
}

static bool write_reroutes(const string& path, const vector<RerouteLog>& log) {
    FILE* fp = fopen(path.c_str(), "wb");
    if (!fp) return false;
    string buf = "{\n  \"reroutes\": [\n";
    for (size_t i = 0; i < log.size(); ++i) {
        const RerouteLog& r = log[i];
        buf += "    {\n";
        buf += "      \"at_minute\": " + to_string(r.at_minute) + ",\n";
        buf += "      \"truck_id\": \"" + r.truck_id + "\",\n";
        buf += "      \"node_id\": \"" + r.node_id + "\",\n";
        buf += "      \"station_id\": \"" + r.station_id + "\",\n";
        buf += "      \"closed_edge_ids\": [";
        for (size_t k = 0; k < r.closed_edge_ids.size(); ++k) {
            buf += "\"" + r.closed_edge_ids[k] + "\"";
            if (k + 1 < r.closed_edge_ids.size()) buf += ", ";
        }
        buf += "],\n";
        buf += "      \"old_edge_ids\": [";
        for (size_t k = 0; k < r.old_edge_ids.size(); ++k) {
            buf += "\"" + r.old_edge_ids[k] + "\"";
            if (k + 1 < r.old_edge_ids.size()) buf += ", ";
        }
        buf += "],\n";
        buf += "      \"new_edge_ids\": [";
        for (size_t k = 0; k < r.new_edge_ids.size(); ++k) {
            buf += "\"" + r.new_edge_ids[k] + "\"";
            if (k + 1 < r.new_edge_ids.size()) buf += ", ";
        }
        buf += "]\n    }";
        if (i + 1 < log.size()) buf += ",";
        buf += "\n";
    }
    buf += "  ]\n}\n";
    if (!buf.empty()) fwrite(buf.data(), 1, buf.size(), fp);
    fclose(fp);
    return true;
}

// ===========================================================================
// Main
// ===========================================================================
int main(int argc, char* argv[]) {
    if (argc < 3) {
        fprintf(stderr,
                "Usage: ./solver_charging <case.json> <solution.json> [pareto|nowait|distance|makespan|balanced]\n"
                "  default objective: pareto (never worse than the baseline on either metric)\n");
        return 1;
    }
    // Default is `pareto`: it keeps both distance and makespan non-worse than the
    // baseline (slide 23's pure `distance`, the idle-minimising `nowait` and the
    // other trade-offs are opt-in).
    Obj obj = OBJ_PARETO;
    if (argc >= 4) obj = parse_obj(argv[3]);
    CaseC c;
    if (!load_case(argv[1], c)) return 1;

    // Candidate seeds: immediate greedy, deferred (batched no-wait) greedy and
    // the interleaved readiness-aware no-wait planner. Metrics come from the
    // dynamic simulation (ground truth: it reproduces exactly what the reference
    // evaluator replays on the emitted edge_ids).
    vector<CPlan> g_immediate = plan_greedy(c, false);
    vector<CPlan> g_deferred = plan_greedy(c, true);
    vector<CPlan> g_nowait = plan_nowait(c);
    Metrics m_imm = simulate_metrics(c, g_immediate);
    Metrics m_def = simulate_metrics(c, g_deferred);
    Metrics m_nw = simulate_metrics(c, g_nowait);

    vector<CPlan> best;
    Metrics bestm;
    bool have = false;
    auto consider = [&](const vector<CPlan>& plan, const Metrics& m) {
        if (!m.complete) return;
        if (!have) { best = plan; bestm = m; have = true; return; }
        bool better = (obj == OBJ_PARETO)
                          ? pareto_better(m, bestm)
                          : (objective_value(m, obj) < objective_value(bestm, obj) - 1e-9);
        if (better) { best = plan; bestm = m; }
    };
    consider(g_immediate, m_imm);
    consider(g_deferred, m_def);
    consider(g_nowait, m_nw);
    if (!have) {
        // Fall back to whichever plan at least evaluates; prefer the immediate one.
        best = g_immediate;
        bestm = m_imm;
    }

    // Improve the chosen seed with tabu search over self-contained jobs.
    tabu_search(c, best, bestm, obj);

    // Simulate to attach edge_ids and produce the re-planning log.
    vector<RerouteLog> log;
    vector<CRouteOut> routes = simulate_charging(c, best, log, &bestm);

    if (!write_solution(argv[2], routes)) return 1;
    write_reroutes(reroute_path_for(argv[2]), log);

    fprintf(stderr,
            "[solver_charging] case=%s period=%s objective=%s complete=%d distance=%.2f makespan=%.2f wait=%.1f unmet=%d low_left=%d reroutes=%zu\n",
            c.id.c_str(), c.period.c_str(), obj_name(obj), bestm.complete ? 1 : 0, bestm.distance, bestm.makespan,
            bestm.wait, bestm.unmet, bestm.low_left, log.size());
    return 0;
}
