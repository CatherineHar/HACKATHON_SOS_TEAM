#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cctype>
#include <vector>
#include <string>
#include <queue>
#include <algorithm>

using namespace std;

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
};

struct Truck {
    int idx = 0;
    string id;
    int start_node_idx = -1;
    int capacity = 10;
    int initial_load = 0;
};

struct StopOut {
    string station_id;
    int pickup = 0;
    int drop = 0;
    vector<string> edge_ids;
};

struct RouteOut {
    string truck_id;
    vector<StopOut> stops;
};

struct PlannedStop {
    string station_id;
    int pickup = 0;
    int drop = 0;
};

struct PlannedRoute {
    string truck_id;
    vector<PlannedStop> stops;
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

struct Event {
    double at_minute = 0.0;
    vector<int> edge_idxs;
};

struct CaseV2 {
    string id;
    string difficulty;
    string period;
    double deadline_minutes = 180.0;
    vector<Node> nodes;
    vector<Edge> edges;
    vector<vector<int>> adj;
    vector<Station> stations;
    vector<Truck> trucks;
    vector<Event> events;

    int find_node(const string& nid) const {
        for (size_t i = 0; i < nodes.size(); ++i) {
            if (nodes[i].id == nid) return static_cast<int>(i);
        }
        return -1;
    }

    int find_edge(const string& eid) const {
        for (size_t i = 0; i < edges.size(); ++i) {
            if (edges[i].id == eid) return static_cast<int>(i);
        }
        return -1;
    }
};

struct PathResult {
    bool found = false;
    double arrival_min = 1e18;
    double added_km = 0.0;
    vector<string> edge_ids;
};

struct PQState {
    double f_time;
    double g_km;
    int node;
    bool operator>(const PQState& o) const {
        if (fabs(f_time - o.f_time) > 1e-9) return f_time > o.f_time;
        return g_km > o.g_km;
    }
};

constexpr double EPS = 1e-9;

// ==========================================
// Flat JSON Store (contiguous children, zero maps)
// ==========================================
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

// ==========================================
// Time-Dependent A* Search
// ==========================================
double heuristic_min(const CaseV2& c, int u, int goal) {
    if (u < 0 || goal < 0 || u >= static_cast<int>(c.nodes.size()) || goal >= static_cast<int>(c.nodes.size())) {
        return 0.0;
    }
    if (!c.nodes[u].has_coords || !c.nodes[goal].has_coords) return 0.0;
    double d = hypot(c.nodes[u].x_km - c.nodes[goal].x_km, c.nodes[u].y_km - c.nodes[goal].y_km);
    return (d / 50.0) * 60.0;
}

PathResult time_dependent_astar(const CaseV2& c, int start_node, int goal_node, double depart_min,
                                const vector<char>* closed_now = nullptr) {
    if (start_node == goal_node) {
        return {true, depart_min, 0.0, {}};
    }
    int n = static_cast<int>(c.nodes.size());
    if (start_node < 0 || goal_node < 0 || start_node >= n || goal_node >= n) {
        return {false, 1e18, 0.0, {}};
    }

    vector<double> best_t(n, 1e18);
    vector<double> best_km(n, 1e18);
    vector<int> parent_edge(n, -1);

    priority_queue<PQState, vector<PQState>, greater<PQState>> pq;
    best_t[start_node] = depart_min;
    best_km[start_node] = 0.0;
    pq.push({depart_min + heuristic_min(c, start_node, goal_node), 0.0, start_node});

    while (!pq.empty()) {
        PQState cur = pq.top();
        pq.pop();
        int u = cur.node;
        double cur_t = best_t[u];
        if (cur.f_time > cur_t + heuristic_min(c, u, goal_node) + 1e-6) continue;

        if (u == goal_node) {
            PathResult res;
            res.found = true;
            res.arrival_min = cur_t;
            res.added_km = best_km[goal_node];
            int curr = goal_node;
            while (curr != start_node) {
                int ei = parent_edge[curr];
                if (ei < 0 || ei >= static_cast<int>(c.edges.size())) {
                    return {false, 1e18, 0.0, {}};
                }
                res.edge_ids.push_back(c.edges[ei].id);
                curr = c.edges[ei].from;
            }
            reverse(res.edge_ids.begin(), res.edge_ids.end());
            return res;
        }

        for (int ei : c.adj[u]) {
            if (ei < 0 || ei >= static_cast<int>(c.edges.size())) continue;
            const Edge& e = c.edges[ei];
            if (closed_now) {
                if ((*closed_now)[ei]) continue;
            } else if (cur_t + EPS >= e.close_at) {
                continue;
            }
            double nt = cur_t + e.travel_minutes;
            double nkm = best_km[u] + e.distance_km;
            if (nt <= c.deadline_minutes + EPS) {
                if (nt < best_t[e.to] - 1e-7 || (fabs(nt - best_t[e.to]) <= 1e-7 && nkm < best_km[e.to] - 1e-7)) {
                    best_t[e.to] = nt;
                    best_km[e.to] = nkm;
                    parent_edge[e.to] = ei;
                    pq.push({nt + heuristic_min(c, e.to, goal_node), nkm, e.to});
                }
            }
        }
    }
    return {false, 1e18, 0.0, {}};
}

static void append_stop(RouteOut& r, const string& sid, int pickup, int drop, const vector<string>& edge_ids) {
    if (pickup == 0 && drop == 0 && edge_ids.empty()) return;
    if (!r.stops.empty() && r.stops.back().station_id == sid && edge_ids.empty() &&
        ((pickup > 0 && r.stops.back().drop == 0) || (drop > 0 && r.stops.back().pickup == 0))) {
        r.stops.back().pickup += pickup;
        r.stops.back().drop += drop;
        return;
    }
    StopOut so;
    so.station_id = sid;
    so.pickup = pickup;
    so.drop = drop;
    so.edge_ids = edge_ids;
    r.stops.push_back(move(so));
}

// ==========================================
// Solver 1: Multi-Stop Capacity-Aware Greedy (batches pickups/drops)
// ==========================================
static bool solve_multistop(const CaseV2& c, vector<RouteOut>& out_routes) {
    int n_st = static_cast<int>(c.stations.size());
    int n_tr = static_cast<int>(c.trucks.size());
    if (n_st == 0 || n_tr == 0) return true;

    vector<int> bal(n_st);
    for (int i = 0; i < n_st; ++i) {
        bal[i] = c.stations[i].available - c.stations[i].target;
    }

    vector<int> cur_node(n_tr);
    vector<int> cur_load(n_tr);
    vector<double> cur_time(n_tr, 0.0);
    vector<RouteOut> routes(n_tr);

    for (int t = 0; t < n_tr; ++t) {
        cur_node[t] = c.trucks[t].start_node_idx;
        cur_load[t] = c.trucks[t].initial_load;
        routes[t].truck_id = c.trucks[t].id;
    }

    for (int iter = 0; iter < 4000; ++iter) {
        bool any_left = false;
        for (int b : bal) if (b != 0) { any_left = true; break; }
        for (int l : cur_load) if (l != 0) { any_left = true; break; }
        if (!any_left) break;

        double best_score = 1e18;
        int best_t = -1;
        int best_s = -1;
        int best_delta = 0;
        PathResult best_pr;

        for (int t = 0; t < n_tr; ++t) {
            int cap = c.trucks[t].capacity;
            for (int s = 0; s < n_st; ++s) {
                if (bal[s] == 0) continue;

                int delta = 0;
                if (bal[s] > 0 && cur_load[t] < cap) {
                    delta = min(bal[s], cap - cur_load[t]); // pickup
                } else if (bal[s] < 0 && cur_load[t] > 0) {
                    delta = -min(-bal[s], cur_load[t]);     // drop
                } else {
                    continue;
                }

                PathResult pr = time_dependent_astar(c, cur_node[t], c.stations[s].node_idx, cur_time[t]);
                if (!pr.found || pr.arrival_min > c.deadline_minutes + EPS) continue;

                double dt = pr.arrival_min - cur_time[t];
                double eff_km = pr.added_km / (static_cast<double>(abs(delta)) + 0.5);
                double score = pr.arrival_min * 0.30 + dt * 0.70 + eff_km * 4.0;

                if (delta < 0 && cur_load[t] >= (cap * 7) / 10) score *= 0.85;
                if (delta > 0 && cur_load[t] > 0 && pr.added_km < 1.2) score *= 0.90;

                if (score < best_score) {
                    best_score = score;
                    best_t = t;
                    best_s = s;
                    best_delta = delta;
                    best_pr = move(pr);
                }
            }
        }

        if (best_t == -1) return false;

        int pick = best_delta > 0 ? best_delta : 0;
        int drop = best_delta < 0 ? -best_delta : 0;
        append_stop(routes[best_t], c.stations[best_s].id, pick, drop, best_pr.edge_ids);
        cur_node[best_t] = c.stations[best_s].node_idx;
        cur_load[best_t] += best_delta;
        cur_time[best_t] = best_pr.arrival_min;
        bal[best_s] -= best_delta;
    }

    for (int b : bal) if (b != 0) return false;
    for (int l : cur_load) if (l != 0) return false;

    out_routes.clear();
    for (auto& r : routes) {
        if (!r.stops.empty()) out_routes.push_back(move(r));
    }
    return true;
}

// ==========================================
// Solver 2: Fallback Pairwise Greedy (guaranteed safe pairs)
// ==========================================
static vector<RouteOut> solve_pairwise(const CaseV2& c) {
    int n_st = static_cast<int>(c.stations.size());
    int n_tr = static_cast<int>(c.trucks.size());
    if (n_st == 0 || n_tr == 0) return {};

    vector<int> bal(n_st);
    for (int i = 0; i < n_st; ++i) {
        bal[i] = c.stations[i].available - c.stations[i].target;
    }

    vector<int> cur_node(n_tr);
    vector<double> cur_time(n_tr, 0.0);
    vector<RouteOut> routes(n_tr);
    for (int t = 0; t < n_tr; ++t) {
        cur_node[t] = c.trucks[t].start_node_idx;
        routes[t].truck_id = c.trucks[t].id;
    }

    for (int iter = 0; iter < 3000; ++iter) {
        bool any_def = false;
        for (int b : bal) if (b < 0) { any_def = true; break; }
        if (!any_def) break;

        double best_score = 1e18;
        int best_t = -1, best_src = -1, best_dst = -1, best_cnt = 0;
        PathResult best_p1, best_p2;

        for (int dst = 0; dst < n_st; ++dst) {
            if (bal[dst] >= 0) continue;
            int need = -bal[dst];
            for (int src = 0; src < n_st; ++src) {
                if (bal[src] <= 0) continue;
                for (int t = 0; t < n_tr; ++t) {
                    int cnt = min({bal[src], need, c.trucks[t].capacity});
                    if (cnt <= 0) continue;

                    PathResult p1 = time_dependent_astar(c, cur_node[t], c.stations[src].node_idx, cur_time[t]);
                    if (!p1.found || p1.arrival_min > c.deadline_minutes + EPS) continue;

                    PathResult p2 = time_dependent_astar(c, c.stations[src].node_idx, c.stations[dst].node_idx, p1.arrival_min);
                    if (!p2.found || p2.arrival_min > c.deadline_minutes + EPS) continue;

                    double km = p1.added_km + p2.added_km;
                    double score = p2.arrival_min + (km / static_cast<double>(cnt)) * 1.5;
                    if (score < best_score) {
                        best_score = score;
                        best_t = t;
                        best_src = src;
                        best_dst = dst;
                        best_cnt = cnt;
                        best_p1 = move(p1);
                        best_p2 = move(p2);
                    }
                }
            }
        }

        if (best_t == -1) break;

        append_stop(routes[best_t], c.stations[best_src].id, best_cnt, 0, best_p1.edge_ids);
        append_stop(routes[best_t], c.stations[best_dst].id, 0, best_cnt, best_p2.edge_ids);
        bal[best_src] -= best_cnt;
        bal[best_dst] += best_cnt;
        cur_node[best_t] = c.stations[best_dst].node_idx;
        cur_time[best_t] = best_p2.arrival_min;
    }

    vector<RouteOut> active;
    for (auto& r : routes) {
        if (!r.stops.empty()) active.push_back(move(r));
    }
    return active;
}

vector<RouteOut> solve_case_v2(const CaseV2& c) {
    vector<RouteOut> routes;
    if (solve_multistop(c, routes)) return routes;
    return solve_pairwise(c);
}

// ==========================================
// Dynamic simulation with online re-planning
// ==========================================
static int station_node_idx(const CaseV2& c, const string& sid) {
    for (const auto& s : c.stations) {
        if (s.id == sid) return s.node_idx;
    }
    return -1;
}

static vector<PlannedRoute> build_stop_plan(const CaseV2& c) {
    vector<RouteOut> routes;
    if (!solve_multistop(c, routes)) routes = solve_pairwise(c);

    vector<PlannedRoute> plan(c.trucks.size());
    for (size_t i = 0; i < c.trucks.size(); ++i) {
        plan[i].truck_id = c.trucks[i].id;
    }
    for (const auto& r : routes) {
        int ti = -1;
        for (size_t i = 0; i < c.trucks.size(); ++i) {
            if (c.trucks[i].id == r.truck_id) { ti = static_cast<int>(i); break; }
        }
        if (ti < 0) continue;
        for (const auto& s : r.stops) {
            PlannedStop ps;
            ps.station_id = s.station_id;
            ps.pickup = s.pickup;
            ps.drop = s.drop;
            plan[ti].stops.push_back(move(ps));
        }
    }
    return plan;
}

struct VanSim {
    int node = -1;
    double time = 0.0;
    int load = 0;
    int stop_idx = 0;
    vector<string> path;
    int path_pos = 0;
    vector<string> leg_edges;
    RouteOut out;
    vector<RerouteLog> reroutes;
};

struct SimPQ {
    double time;
    int truck;
    bool operator>(const SimPQ& o) const { return time > o.time; }
};

static vector<RouteOut> simulate_dynamic(const CaseV2& c, const vector<PlannedRoute>& plan,
                                         vector<RerouteLog>& log) {
    int n_tr = static_cast<int>(c.trucks.size());
    int n_edges = static_cast<int>(c.edges.size());
    vector<VanSim> vans(n_tr);
    for (int t = 0; t < n_tr; ++t) {
        vans[t].node = c.trucks[t].start_node_idx;
        vans[t].time = 0.0;
        vans[t].load = c.trucks[t].initial_load;
        vans[t].out.truck_id = c.trucks[t].id;
    }

    vector<char> closed_now(n_edges, 0);
    size_t ev = 0;

    for (int t = 0; t < n_tr; ++t) {
        if (plan[t].stops.empty()) continue;
        int target = station_node_idx(c, plan[t].stops[0].station_id);
        PathResult pr = time_dependent_astar(c, vans[t].node, target, 0.0, &closed_now);
        if (pr.found) {
            vans[t].path = pr.edge_ids;
            vans[t].path_pos = 0;
        }
    }

    priority_queue<SimPQ, vector<SimPQ>, greater<SimPQ>> pq;
    for (int t = 0; t < n_tr; ++t) {
        if (!plan[t].stops.empty()) pq.push({0.0, t});
    }

    while (!pq.empty()) {
        SimPQ cur = pq.top();
        pq.pop();
        double now = cur.time;
        int t = cur.truck;
        VanSim& v = vans[t];

        while (ev < c.events.size() && c.events[ev].at_minute <= now + EPS) {
            for (int ei : c.events[ev].edge_idxs) {
                if (ei >= 0 && ei < n_edges) closed_now[ei] = 1;
            }
            ++ev;
        }

        if (v.path_pos >= static_cast<int>(v.path.size())) {
            if (v.stop_idx >= static_cast<int>(plan[t].stops.size())) continue;
            int target = station_node_idx(c, plan[t].stops[v.stop_idx].station_id);
            if (v.node != target) continue;

            const PlannedStop& ps = plan[t].stops[v.stop_idx];
            v.load = v.load - ps.drop + ps.pickup;
            StopOut so;
            so.station_id = ps.station_id;
            so.pickup = ps.pickup;
            so.drop = ps.drop;
            so.edge_ids = v.leg_edges;
            v.out.stops.push_back(move(so));
            v.leg_edges.clear();
            v.stop_idx++;

            if (v.stop_idx < static_cast<int>(plan[t].stops.size())) {
                int nxt = station_node_idx(c, plan[t].stops[v.stop_idx].station_id);
                PathResult pr = time_dependent_astar(c, v.node, nxt, v.time, &closed_now);
                if (pr.found) {
                    v.path = pr.edge_ids;
                    v.path_pos = 0;
                } else {
                    v.path.clear();
                    v.path_pos = 0;
                }
                pq.push({v.time, t});
            }
            continue;
        }

        int ei = c.find_edge(v.path[v.path_pos]);
        if (ei < 0) {
            v.path_pos++;
            pq.push({v.time, t});
            continue;
        }

        if (closed_now[ei]) {
            int target = station_node_idx(c, plan[t].stops[v.stop_idx].station_id);
            PathResult pr = time_dependent_astar(c, v.node, target, v.time, &closed_now);

            RerouteLog rl;
            rl.at_minute = v.time;
            rl.truck_id = c.trucks[t].id;
            rl.node_id = c.nodes[v.node].id;
            rl.station_id = plan[t].stops[v.stop_idx].station_id;
            for (int k = v.path_pos; k < static_cast<int>(v.path.size()); ++k) {
                int oei = c.find_edge(v.path[k]);
                if (oei >= 0 && closed_now[oei]) rl.closed_edge_ids.push_back(v.path[k]);
            }
            rl.old_edge_ids.assign(v.path.begin() + v.path_pos, v.path.end());
            if (pr.found) rl.new_edge_ids = pr.edge_ids;
            log.push_back(rl);
            v.reroutes.push_back(rl);

            if (pr.found) {
                v.path = pr.edge_ids;
                v.path_pos = 0;
            } else {
                v.path.clear();
                v.path_pos = 0;
            }
            pq.push({v.time, t});
            continue;
        }

        const Edge& e = c.edges[ei];
        v.time += e.travel_minutes;
        v.node = e.to;
        v.leg_edges.push_back(e.id);
        v.path_pos++;
        pq.push({v.time, t});
    }

    vector<RouteOut> out;
    for (auto& v : vans) {
        if (!v.out.stops.empty()) out.push_back(move(v.out));
    }
    return out;
}

// ==========================================
// File I/O (pure C stdio, MinGW safe)
// ==========================================
static bool read_entire_file(const char* path, string& out) {
    FILE* fp = fopen(path, "rb");
    if (!fp) return false;
    if (fseek(fp, 0, SEEK_END) != 0) {
        fclose(fp);
        return false;
    }
    long sz = ftell(fp);
    if (sz < 0) {
        fclose(fp);
        return false;
    }
    rewind(fp);
    out.resize(static_cast<size_t>(sz));
    if (sz > 0) {
        size_t got = fread(&out[0], 1, static_cast<size_t>(sz), fp);
        out.resize(got);
    }
    fclose(fp);
    return true;
}

bool load_case(const string& path, CaseV2& c) {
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

    int ver = st.as_int(st.get_field(root, "version"), 0);
    if (ver != 2) {
        fprintf(stderr, "Expected version 2\n");
        return false;
    }

    c.id = st.as_str(st.get_field(root, "id"));
    c.difficulty = st.as_str(st.get_field(root, "difficulty"));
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
            double at_m = st.as_double(st.get_field(evi, "at_minute"), 1e18);
            Event ev;
            ev.at_minute = at_m;
            int eids_f = st.get_field(evi, "edge_ids");
            if (eids_f >= 0 && st.vals[eids_f].kind == 4) {
                int es = st.vals[eids_f].start;
                int ee = es + st.vals[eids_f].count;
                for (int j = es; j < ee; ++j) {
                    string eid = st.as_str(st.arr_items[j]);
                    int e_idx_found = c.find_edge(eid);
                    if (e_idx_found >= 0) {
                        c.edges[e_idx_found].close_at = min(c.edges[e_idx_found].close_at, at_m);
                        ev.edge_idxs.push_back(e_idx_found);
                    }
                }
            }
            c.events.push_back(move(ev));
        }
        sort(c.events.begin(), c.events.end(), [](const Event& a, const Event& b) {
            return a.at_minute < b.at_minute;
        });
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
            c.stations.push_back(move(s));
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

bool write_solution(const string& path, const vector<RouteOut>& routes) {
    FILE* fp = fopen(path.c_str(), "wb");
    if (!fp) {
        fprintf(stderr, "Cannot write output: %s\n", path.c_str());
        return false;
    }
    string buf;
    buf += "{\n  \"routes\": [\n";
    for (size_t i = 0; i < routes.size(); ++i) {
        buf += "    {\n      \"truck_id\": \"" + routes[i].truck_id + "\",\n      \"stops\": [\n";
        for (size_t j = 0; j < routes[i].stops.size(); ++j) {
            const auto& st = routes[i].stops[j];
            buf += "        {\"station_id\": \"" + st.station_id + "\"";
            if (st.pickup > 0) buf += ", \"pickup\": " + to_string(st.pickup);
            if (st.drop > 0) buf += ", \"drop\": " + to_string(st.drop);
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
    if (!buf.empty()) {
        fwrite(buf.data(), 1, buf.size(), fp);
    }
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

int main(int argc, char* argv[]) {
    if (argc < 3) {
        fprintf(stderr, "Usage: ./solver_v2 <case.json> <solution.json>\n");
        return 1;
    }
    CaseV2 c;
    if (!load_case(argv[1], c)) return 1;

    vector<PlannedRoute> plan = build_stop_plan(c);
    vector<RerouteLog> log;
    vector<RouteOut> routes = simulate_dynamic(c, plan, log);

    if (!write_solution(argv[2], routes)) return 1;
    write_reroutes(reroute_path_for(argv[2]), log);
    return 0;
}
