#include "include/space_time_a_star.h"

SpaceTimeAStar::SpaceTimeAStar(Env* env) : env(env), env_size_(env->size()), rrs_(nullptr) {
}

Path SpaceTimeAStar::reconstruct_path(int start, Node* node) {
    Path path = {node->node_id};
    while (node->parent != nullptr) {
        node = node->parent;
        path.push_back(node->node_id);
    }
    std::ranges::reverse(path);
    return path;
}

std::unique_ptr<ResumableSearch> SpaceTimeAStar::reverse_resumable_search(int node_id) {
    if (env->has_heuristic())
        return std::make_unique<ResumableAStar>(env, node_id, true);
    else
        return std::make_unique<ResumableDijkstra>(env, node_id, true);
}

ResumableSearch* SpaceTimeAStar::ensure_rrs(ResumableSearch* rrs, int goal) {
    if (rrs) {
        if (rrs->env != env)
            throw std::invalid_argument("Reverse search belongs to a different environment");
        return rrs;
    }

    if (!rrs_ || rrs_->is_stale())
        rrs_ = reverse_resumable_search(goal);
    else
        rrs_->set_start_node(goal);

    return rrs_.get();
}

SpaceTimeAStar::Node& SpaceTimeAStar::relax_node(
    NodeMap& nodes, Queue& openset, Node* parent,
    int node_id, double cost, double heuristic
) const {
    int time = parent->time + 1;
    double distance = parent->distance + cost;
    double f = distance + heuristic;

    auto [it, inserted] = nodes.try_emplace(
        state_key(node_id, time), parent, node_id, time, distance, f
    );
    Node& node = it->second;
    if (inserted) {
        openset.push({f, &node});
    }
    else if (distance < node.distance) {
        node.parent = parent;
        node.distance = distance;
        node.f = f;
        openset.push({f, &node});
    }
    return node;
}

Path SpaceTimeAStar::find_path(int start, int end) {
    return find_path_with_depth_limit(start, end, 100, nullptr);
}

Path SpaceTimeAStar::find_path_with_depth_limit(
    int start,
    int goal,
    int search_depth,
    const ReservationTable *rt,
    ResumableSearch *rrs,
    int min_terminal_time,
    int start_time
) {
    rrs = ensure_rrs(rrs, goal);

    double f0 = rrs->distance(start);
    if (f0 == -1) {
        // unreachable
        return {};
    }

    int max_terminal_time = start_time + search_depth;

    Queue openset;

    NodeMap nodes;
    auto root = nodes.try_emplace(
        state_key(start, start_time), nullptr, start, start_time, 0, f0
    ).first;
    openset.push({0, &root->second});

    auto process_node = [&] (int node_id, double cost, Node* current) -> Node* {
        double h = rrs->distance(node_id);
        if (h == -1)
            return nullptr;
        return &relax_node(nodes, openset, current, node_id, cost, h);
    };

    while (!openset.empty()) {
        auto [f, current] = openset.top();
        openset.pop();

        int t = current->time;
        int n = current->node_id;

        if (n == goal) {
            if (t >= min_terminal_time)
                return reconstruct_path(start, current);
            else if (t == -1) {
                // terminal node
                return reconstruct_path(start, current->parent);
            }
        }

        if (f > current->f)
            continue;

        if (t >= max_terminal_time) {
            // terminal node
            if (Node* terminal = process_node(goal, rrs->distance(n), current))
                terminal->time = -1;
            continue;
        }

        const auto moves = env->neighbors(n, neighbor_buffer_, false, true);
        if (!rt) {
            for (const auto& [node_id, cost] : moves)
                process_node(node_id, cost, current);
        }
        else {
            const auto& reserved_edges = rt->get_reserved_edges(t, n);
            for (const auto& [node_id, cost] : moves) {
                if (!reserved_edges.contains(node_id) && !rt->is_reserved(t + 1, node_id))
                    process_node(node_id, cost, current);
            }
        }
    }

    return {};
}


Path SpaceTimeAStar::find_path_with_exact_length(
    int start,
    int goal,
    int length,
    const ReservationTable *rt,
    int start_time
) {
    int terminal_time = start_time + length;

    Queue openset;

    NodeMap nodes;
    auto root = nodes.try_emplace(
        state_key(start, start_time), nullptr, start, start_time, 0, 0
    ).first;
    openset.push({0, &root->second});

    auto process_node = [&] (int node_id, double cost, Node* current) {
        double h = env->has_heuristic() ? env->estimate_distance(node_id, goal) : 0;
        relax_node(nodes, openset, current, node_id, cost, h);
    };

    while (!openset.empty()) {
        auto [f, current] = openset.top();
        openset.pop();

        int time = current->time;

        if (time == terminal_time) {
            if (current->node_id == goal)
                return reconstruct_path(start, current);
            continue;
        }

        if (f > current->f)
            continue;

        const auto moves = env->neighbors(current->node_id, neighbor_buffer_, false, true);
        if (!rt) {
            for (const auto& [node_id, cost] : moves)
                process_node(node_id, cost, current);
        }
        else {
            const auto& reserved_edges = rt->get_reserved_edges(time, current->node_id);
            for (const auto& [node_id, cost] : moves) {
                if (!reserved_edges.contains(node_id) && !rt->is_reserved(time + 1, node_id))
                    process_node(node_id, cost, current);
            }
        }
    }

    return {};
}


Path SpaceTimeAStar::find_path_with_length_limit(
    int start,
    int goal,
    int max_length,
    const ReservationTable *rt,
    ResumableSearch* rrs,
    int min_terminal_time,
    int start_time
) {
    rrs = ensure_rrs(rrs, goal);

    ResumableSearch& rrs_ = *rrs;
    if (rrs_.distance(start) < 0)
        return {};

    int terminal_time = start_time + max_length;

    Queue openset;

    NodeMap nodes;
    auto root = nodes.try_emplace(
        state_key(start, start_time), nullptr, start, start_time, 0, 0
    ).first;
    openset.push({0, &root->second});

    auto process_node = [&] (int node_id, double cost, Node* current) {
        double h = rrs_.distance(node_id);
        relax_node(nodes, openset, current, node_id, cost, h);
    };

    while (!openset.empty()) {
        auto [f, current] = openset.top();
        openset.pop();

        int time = current->time;

        if (time >= min_terminal_time && current->node_id == goal)
            return reconstruct_path(start, current);

        if (time >= terminal_time)
            continue;

        if (f > current->f)
            continue;

        const auto moves = env->neighbors(current->node_id, neighbor_buffer_, false, true);
        if (!rt) {
            for (const auto& [node_id, cost] : moves)
                process_node(node_id, cost, current);
        }
        else {
            const auto& reserved_edges = rt->get_reserved_edges(time, current->node_id);
            for (const auto& [node_id, cost] : moves) {
                if (!reserved_edges.contains(node_id) && !rt->is_reserved(time + 1, node_id))
                    process_node(node_id, cost, current);
            }
        }
    }

    return {};
}
