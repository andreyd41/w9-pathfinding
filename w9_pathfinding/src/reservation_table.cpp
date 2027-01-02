#include "include/reservation_table.h"

using std::cout;
using std::endl;

ReservationTable::ReservationTable(int env_size) : env_size(env_size) {
}

ReservationTable::ReservationTable(const ReservationTable& rt) : ReservationTable(rt.env_size) {
    vertex_constraints_ = rt.vertex_constraints_;
    edge_constraints_ = rt.edge_constraints_;
    semi_static_constraints_ = rt.semi_static_constraints_;
    max_time_ = rt.max_time_;
}

ReservationTable& ReservationTable::operator=(const ReservationTable& rt) {
    if (env_size != rt.env_size) {
        throw std::invalid_argument("env_size should be the same");
    }
    mark_changed();
    vertex_constraints_ = rt.vertex_constraints_;
    edge_constraints_ = rt.edge_constraints_;
    semi_static_constraints_ = rt.semi_static_constraints_;
    max_time_ = rt.max_time_;
    return *this;
}

void ReservationTable::add_vertex_constraint(int time, int node_id) {
    mark_changed();
    if (time > max_time_)
        max_time_ = time;
    vertex_constraints_.insert(state_key(node_id, time));
}

void ReservationTable::add_edge_constraint(int time, int n1, int n2) {
    mark_changed();
    edge_constraints_[state_key(n1, time)].insert(n2);
}

void ReservationTable::add_semi_static_constraint(int time, int node_id) {
    mark_changed();
    auto it = semi_static_constraints_.try_emplace(node_id, time).first;
    it->second = std::min(it->second, time);
}

bool ReservationTable::is_reserved(int time, int node_id) const {
    if (vertex_constraints_.contains(state_key(node_id, time)))
        return true;

    if (semi_static_constraints_.contains(node_id)) {
        if (semi_static_constraints_.at(node_id) <= time)
            return true;
    }

    return false;
}

bool ReservationTable::is_reserved_edge(int time, int n1, int n2) const {
    auto it = edge_constraints_.find(state_key(n1, time));
    return it != edge_constraints_.end() && it->second.contains(n2);
}

const std::unordered_set<int>& ReservationTable::get_reserved_edges(int time, int node_id) const {
    auto it = edge_constraints_.find(state_key(node_id, time));
    if (it != edge_constraints_.end())
        return it->second;

    static const std::unordered_set<int> empty;
    return empty;
}

void ReservationTable::add_path(
    int start_time,
    vector<int> &path,
    bool reserve_destination,
    bool add_edge_constraints
) {
    mark_changed();
    if (path.empty())
        return;

    for (size_t i = 0; i < path.size(); i++) {
        int time = start_time + i;
        if (time > max_time_) {
            max_time_ = time;
        }
        if (add_edge_constraints && i > 0) {
            edge_constraints_[state_key(path[i], time - 1)].insert(path[i - 1]);
        }
        vertex_constraints_.insert(state_key(path[i], time));
    }

    if (reserve_destination) {
        int node_id = path.back();
        int time = start_time + path.size();
        auto it = semi_static_constraints_.try_emplace(node_id, time).first;
        it->second = std::min(it->second, time);
    }
}

int ReservationTable::last_time_reserved(int node_id) const {
    for (int time = max_time_; time >= 0; time--) {
        if (vertex_constraints_.contains(state_key(node_id, time))) {
            return time;
        }
    }
    return 0;
}

void ReservationTable::print() const {
    if (empty()) {
        cout << "No constraints" << endl;
        return;
    }

    if (!vertex_constraints_.empty()) {
        cout << "Vertex constraints:" << endl;
        for (auto key : vertex_constraints_) {
            int time = key / env_size;
            int node_id = key % env_size;
            cout << "- time=" << time << ", node=" << node_id << endl;
        }
    }

    if (!edge_constraints_.empty()) {
        cout << "Edge constraints:" << endl;
        for (auto &[key, d] : edge_constraints_) {
            int time = key / env_size;
            int n1 = key % env_size;
            for (auto n2 : d) {
                cout << "- time=" << time << ", edge=" << n1 << "->" << n2 << endl;
            }
        }
    }

    if (!semi_static_constraints_.empty()) {
        cout << "Semi static constraints:" << endl;
        for (auto &[node_id, time] : semi_static_constraints_) {
            cout << "- time=" << time << ", node=" << node_id << endl;
        }
    }
}

bool ReservationTable::empty() const {
    return vertex_constraints_.empty() && edge_constraints_.empty() && semi_static_constraints_.empty();
}
