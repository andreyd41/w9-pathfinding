#pragma once

#include <vector>
#include <cstdint>
#include <iostream>
#include <unordered_set>
#include <unordered_map>

using std::pair;
using std::vector;


class ReservationTable {
    public:
        const int env_size;

        ReservationTable(int env_size);
        ReservationTable(const ReservationTable& rt);

        ReservationTable& operator=(const ReservationTable& rt);

        std::uint64_t revision() const {
            return revision_;
        }

        void add_vertex_constraint(int time, int node_id);
        void add_edge_constraint(int time, int n1, int n2);
        void add_semi_static_constraint(int time, int node_id);
        bool is_reserved(int time, int node_id) const;
        bool is_reserved_edge(int time, int n1, int n2) const;
        bool has_permanent_constraint(int node_id) const {
            return semi_static_constraints_.contains(node_id);
        }
        const std::unordered_set<int>& get_reserved_edges(int time, int node_id) const;
        const std::unordered_map<int, int>& get_semi_static_constraints() const {
            return semi_static_constraints_;
        }
        void add_path(int start_time, vector<int> &path, bool reserve_destination, bool add_edge_constraints);
        int last_time_reserved(int node_id) const;
        void print() const;
        bool empty() const;

    private:
        // Incremented on edits so cached searches can detect stale results.
        std::uint64_t revision_ = 0;
        int max_time_ = 0;

        // nodes in space-time reserved by other agents
        // {(time, node_id), ...}
        std::unordered_set<std::uint64_t> vertex_constraints_;

        // static obstacles from specific times, e.g. agents that have reached their destinations
        // node_id -> start time
        std::unordered_map<int, int> semi_static_constraints_;

        // edges in space-time reserved by other agents
        // (time, node_id) -> {node_id, ...}
        std::unordered_map<std::uint64_t, std::unordered_set<int>> edge_constraints_;

        void mark_changed() {
            ++revision_;
        }

        std::uint64_t state_key(int node_id, int time) const {
            return static_cast<std::uint64_t>(time) * env_size + node_id;
        }
};
