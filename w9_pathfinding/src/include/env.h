#pragma once

#include <cmath>
#include <cstdint>
#include <memory>
#include <queue>
#include <array>
#include <span>
#include <utility>
#include <vector>
#include <string>
#include <random>
#include <numeric>
#include <ostream>
#include <cassert>
#include <iostream>
#include <algorithm>
#include <stdexcept>
#include <unordered_map>

using std::cout;
using std::endl;
using std::pair;
using std::vector;
using std::priority_queue;

typedef vector<int> Path;

using Neighbor = pair<int, double>;  // (node_id, edge_cost)
using NeighborBuffer = vector<Neighbor>;


class Env {
    public:
        Env() {};
        virtual ~Env() {};

        std::uint64_t revision() const {
            return revision_;
        }

        // Returns the number of nodes (vertices) in the environment.
        virtual size_t size() const = 0;

        // Returns a view of the node's neighbors (neighbor_id, edge_cost) stored in buffer.
        virtual std::span<const Neighbor> neighbors(
            int node, NeighborBuffer& buffer, bool reversed=false, bool include_self=false
        ) const = 0;

        // Returns a vector of the node's neighbors (neighbor_id, edge_cost).
        virtual vector<Neighbor> get_neighbors(
            int node, bool reversed=false, bool include_self=false
        ) const;

        // Indicates whether the implementation provides a heuristic function (estimate_distance).
        virtual bool has_heuristic() const = 0;

        // Estimates a lower bound on the cost between two vertices.
        // This function is used as a heuristic in A*-like search algorithms.
        // Only valid if `has_heuristic()` returns true.
        virtual double estimate_distance(int v1, int v2) const = 0;

        // Computes the total cost of a path
        virtual double calculate_cost(const Path& path);

        // Checks whether all consecutive node pairs in the path are connected by an edge.
        bool is_valid_path(const Path& path) const;

        // returns true if there is a path of length 1 from vertex v1 to vertex v2
        virtual bool adjacent(int v1, int v2) const;

        virtual std::string node_to_string(int v) const;
        void print_path(const Path& path) const;

        double min_weight() const {
            return min_weight_;
        }

    protected:
        void mark_changed() {
            ++revision_;
        }

        template<typename T>
        void set_option(T& option, T value) {
            if (option != value) {
                option = value;
                mark_changed();
            }
        }

        // the minimum value in weights, used in the heuristic function (estimate_distance)
        double min_weight_ = 1.0;

    private:
        // Incremented on edits so cached searches can detect stale results.
        std::uint64_t revision_ = 0;

        // For multi agent path finding
        // if edge_collision_ is true, two agents can not pass on the same edge
        // at the same time in two different directions
        bool edge_collision_ = false;

    public:
        virtual void set_edge_collision(bool b) {
            set_option(edge_collision_, b);
        }

        bool edge_collision() const {
            return edge_collision_;
        }

        // Removes all connections to and from a node while preserving its ID.
        virtual void disconnect_node(int node) = 0;
        virtual std::unique_ptr<Env> clone() const = 0;
};


class GridEnv : public Env {

    public:
        size_t size() const override {
            return weights_.size();
        }

        bool has_heuristic() const override {
            return true;
        }

        double get_weight(int node) const {
            return weights_.at(node);
        }

        vector<double> get_weights() const {
            return weights_;
        }

        bool has_obstacle(int node) const {
            return get_weight(node) == -1;
        }

        void add_obstacle(int node) {
            update_weight(node, -1);
        }

        void disconnect_node(int node) override {
            add_obstacle(node);
        }

        void remove_obstacle(int node) {
            update_weight(node, 1);
        }

        void clear_weights() {
            std::ranges::fill(weights_, 1);
            min_weight_ = 1;
            mark_changed();
        }

        void update_weight(int node, double w);
        void set_weights(vector<double> &weights);

        void set_pause_weight(double w);
        void set_pause_weights(vector<double> &weights);
        double get_pause_weight(int node) const;
        vector<double> get_pause_weights() const;

        void clear_pause_weights() {
            set_pause_weight(1);
        }

    protected:
        // weights_[i] - cost to move to node i.
        // If weights_[i] == -1, the node i is considered an impassable obstacle and is unreachable.
        vector<double> weights_;

        // Default pause cost for all nodes.
        // Used when pause_weights_ is empty.
        double pause_weight_ = 1;

        // pause_weights_[i] - cost to pause at node i.
        // If pause_weights_[i] == -1, pausing is not allowed at node i.
        vector<double> pause_weights_;
};
