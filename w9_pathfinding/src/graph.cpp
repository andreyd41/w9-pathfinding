#include <algorithm>

#include "include/graph.h"
#define _unused(x) ((void)(x))


Graph::Graph(int num_vertices, bool directed) : num_vertices_(num_vertices), directed_(directed) {
    edges_.resize(num_vertices_, vector<Edge>(0));
}

Graph::Graph(int num_vertices, bool undirected, vector<vector<double>> coordinates) : Graph(num_vertices, undirected) {
    set_coordinates(coordinates);
}

bool Graph::is_directed_graph() const {
    return directed_;
}

void Graph::set_coordinates(vector<vector<double>> &coordinates) {
    if (coordinates.size() == 0)
        return;

    assert(int(coordinates.size()) == num_vertices_);
    if (num_vertices_ > 0) {
        size_t d = coordinates[0].size();
        _unused(d);
        assert(d > 0);
        for (const vector<double> &x : coordinates) {
            _unused(x);
            assert(x.size() == d);
        }
    }
    coordinates_ = coordinates;
    mark_changed();
}

size_t Graph::size() const {
    return num_vertices_;
}

size_t Graph::num_edges() const {
    size_t count = 0;
    for (const vector<Edge> &e : edges_) {
        count += e.size();
    }
    return count;
}

void Graph::add_edge(int start, int end, double cost) {
    if (cost < min_weight_)
        min_weight_ = cost;
    edges_[start].push_back(Edge(end, cost));
    if (!reversed_edges_.empty())
        reversed_edges_[end].push_back(Edge(start, cost));
    mark_changed();
}

void Graph::add_edges(vector<int> starts, vector<int> ends, vector<double> costs) {
    for (size_t i = 0; i < starts.size(); i++) {
        add_edge(starts[i], ends[i], costs[i]);
    }
}

void Graph::disconnect_node(int node) {
    if (node < 0 || node >= num_vertices_)
        throw std::invalid_argument("Node " + std::to_string(node) + " is out of the graph");

    edges_[node].clear();
    for (auto& edges : edges_) {
        const auto first_removed = std::remove_if(edges.begin(), edges.end(), [node](const Edge& edge) {
            return edge.node_id == node;
        });
        edges.erase(first_removed, edges.end());
    }
    reversed_edges_.clear();
    mark_changed();
}

vector<vector<double>> Graph::get_edges() const {
    vector<vector<double>> raw;
    for (int i = 0; i < num_vertices_; i++) {
        for (const Edge &e: edges_[i]) {
            raw.push_back({double(i), double(e.node_id), e.cost});
        }
    }
    return raw;
}

vector<vector<double>> Graph::get_coordinates() const {
    return coordinates_;
}

std::span<const Neighbor> Graph::neighbors(
    int node, NeighborBuffer& buffer, bool reversed, bool include_self
) const {
    buffer.clear();

    auto add_edges = [&] (const vector<Edge> &edges) {
        for (const Edge &e : edges) {
            if (include_self || e.node_id != node)
                buffer.emplace_back(e.node_id, e.cost);
        }
    };

    if (directed_) {
        if (!reversed) {
            buffer.reserve(edges_[node].size());
            add_edges(edges_[node]);
        }
        else {
            if (reversed_edges_.empty())
                update_reversed_edges();

            buffer.reserve(reversed_edges_[node].size());
            add_edges(reversed_edges_[node]);
        }
    }
    else {
        if (reversed_edges_.empty())
            update_reversed_edges();

        buffer.reserve(edges_[node].size() + reversed_edges_[node].size());
        add_edges(edges_[node]);
        add_edges(reversed_edges_[node]);
    }

    return buffer;
}

bool Graph::has_heuristic() const {
    return (num_vertices_ == 0) || (coordinates_.size() > 0);
}

double Graph::estimate_distance(int v1, int v2) const {
    assert(has_heuristic());

    const vector<double> &c1 = coordinates_[v1];
    const vector<double> &c2 = coordinates_[v2];

    double distance = 0;
    for (unsigned int i = 0; i < c1.size(); i++) {
        distance += std::pow(c1[i] - c2[i], 2);
    }
    distance = std::sqrt(distance);
    return distance;
}

Graph* Graph::create_reversed_graph() const {
    Graph* reversed_graph = new Graph(num_vertices_, directed_, coordinates_);
    for (int i = 0; i < num_vertices_; i++) {
        for (const Edge &e: edges_[i]) {
            reversed_graph->add_edge(e.node_id, i, e.cost);
        }
    }
    return reversed_graph;
}

Env* Graph::reverse() const {
    return create_reversed_graph();
}

void Graph::reverse_inplace() {
    if (!directed_)
        return;

    vector<int> new_starts, new_ends;
    vector<double> new_costs;
    for (int i = 0; i < num_vertices_; i++) {
        for (const Edge &e: edges_[i]) {
            new_starts.push_back(e.node_id);
            new_ends.push_back(i);
            new_costs.push_back(e.cost);
        }
        edges_[i].clear();
    }

    reversed_edges_.clear();
    add_edges(new_starts, new_ends, new_costs);
}

bool Graph::adjacent(int v1, int v2) const {
    if (v1 < 0 || v1 >= num_vertices_ || v2 < 0 || v2 >= num_vertices_)
        return false;

    auto has_edge = [this](int from, int to) {
        const auto& edges = edges_[from];
        return std::ranges::find(edges, to, &Edge::node_id) != edges.end();
    };

    if (directed_) {
        return has_edge(v1, v2);
    }
    else {
        // Undirected edges can be stored in either direction.
        return has_edge(v1, v2) || has_edge(v2, v1);
    }
}

void Graph::set_edge_collision(bool b) {
    if (b && !is_directed_graph()) {
        throw std::invalid_argument("An undirected graph does not support edge collisions");
    }
    Env::set_edge_collision(b);
}

void Graph::update_reversed_edges() const {
    reversed_edges_.clear();

    reversed_edges_.resize(num_vertices_, vector<Edge>(0));
    for (int i = 0; i < num_vertices_; i++) {
        for (const Edge &e: edges_[i]) {
            reversed_edges_[e.node_id].push_back(Edge(i, e.cost));
        }
    }
}
