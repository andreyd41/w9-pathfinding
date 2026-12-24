#pragma once

#include "reservation_table.h"
#include "resumable_search.h"


class ResumableSpaceTimeDijkstra : public ResumableSearch {
    // Space-time version of the Resumable Dijkstra algorithm.

    public:
        // terminal_time defines the planning horizon.
        // The search only considers states (node, t) where t <= terminal_time.
        // Paths arriving after terminal_time are not explored.
        ResumableSpaceTimeDijkstra(
            Env* env,
            int start,
            int time_horizon,
            const ReservationTable *rt
        );

        bool is_stale() const override {
            return ResumableSearch::is_stale() || (rt_ && rt_revision_ != rt_->revision());
        }

        // Returns the minimal cost from (start, 0) to (node_id, t)
        // for any t <= terminal_time. If unreachable, returns -1.
        double distance(int node_id) override;

        // Returns the minimal cost from (start, 0) to (node_id, time).
        // If unreachable, returns -1.
        double distance(int node_id, int time);

        // Returns the optimal path from (start, 0) to (node_id, t)
        // for any t <= terminal_time. If unreachable, returns an empty vector.
        Path find_path(int node_id) override;

        // Returns the optimal path from (start, 0) to (node_id, time).
        // If unreachable, returns an empty vector.
        Path find_path(int node_id, int time);

    private:

        struct Node {
            Node* parent;
            int node_id;
            int time;
            double distance;
            bool closed;

            Node() : parent(nullptr), node_id(-1), time(0), distance(0), closed(false) {}
            Node(Node* parent, int node_id, int time, double distance) :
                parent(parent), node_id(node_id), time(time), distance(distance), closed(false) {}
        };

        std::uint64_t env_size_ = 0;
        int time_horizon_ = 0;
        const ReservationTable* rt_;
        std::uint64_t rt_revision_ = 0;

        typedef pair<double, Node*> key;
        struct KeyCompare {
            bool operator()(const key& a, const key& b) const {
                if (a.first != b.first)
                    return a.first > b.first;  // smaller cost first

                if (a.second->node_id != b.second->node_id)
                    return a.second->node_id > b.second->node_id;

                return a.second->time > b.second->time; // earlier time first
            }
        };
        typedef priority_queue<key, vector<key>, KeyCompare> Queue;

        Queue openset_;
        std::unordered_map<std::uint64_t, Node> nodes_;

        std::uint64_t state_key(int node_id, int time) const {
            return time * env_size_ + node_id;
        }

        void reset_search() override;
        Node* get_node(int node_id, int time);
        Node* search(int node_id, int time);
        Path reconstruct_path(Node* node);
        void print_node(Node& node);
};
