#pragma once

#include "env.h"


class Graph : public Env {

    struct Edge {
        int node_id;
        double cost;

        Edge() : node_id(0), cost(1) {};
        Edge(int node_id, double cost) : node_id(node_id), cost(cost) {};
    };

    public:
        Graph(int num_vertices, bool directed);
        Graph(int num_vertices, bool directed, vector<vector<double>> coordinates);
        bool is_directed_graph() const;
        size_t size() const override;
        size_t num_edges() const;
        void add_edge(int start, int end, double cost);
        void add_edges(vector<int> starts, vector<int> ends, vector<double> costs);
        void disconnect_node(int node) override;
        std::unique_ptr<Env> clone() const override {
            return std::make_unique<Graph>(*this);
        }
        std::span<const Neighbor> neighbors(
            int node, NeighborBuffer& buffer, bool reversed=false, bool include_self=false
        ) const override;
        vector<vector<double>> get_edges() const;
        vector<vector<double>> get_coordinates() const;
        void set_coordinates(vector<vector<double>> &coordinates);
        bool has_heuristic() const override;
        double estimate_distance(int v1, int v2) const override;
        Env* reverse() const;
        Graph* create_reversed_graph() const;
        void reverse_inplace();
        bool adjacent(int v1, int v2) const override;
        void set_edge_collision(bool b) override;

    private:
        int num_vertices_;
        const bool directed_;
        vector<vector<Edge>> edges_;
        mutable vector<vector<Edge>> reversed_edges_;  // Built on demand
        vector<vector<double>> coordinates_;

        void update_reversed_edges() const;
};
