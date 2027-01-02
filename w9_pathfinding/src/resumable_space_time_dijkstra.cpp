#include "include/resumable_space_time_dijkstra.h"


ResumableSpaceTimeDijkstra::ResumableSpaceTimeDijkstra(
    Env *env, int start, int time_horizon, const ReservationTable *rt
) : ResumableSearch(env, start), time_horizon_(time_horizon), rt_(rt) {
    reset();
}

void ResumableSpaceTimeDijkstra::reset_search() {
    openset_ = Queue();
    nodes_.clear();
    env_size_ = env->size();
    if (rt_)
        rt_revision_ = rt_->revision();

    auto start = nodes_.try_emplace(state_key(start_, 0), nullptr, start_, 0, 0).first;
    openset_.push({0, &start->second});
}

double ResumableSpaceTimeDijkstra::distance(int node_id) {
    return distance(node_id, -1);
}

double ResumableSpaceTimeDijkstra::distance(int node_id, int time) {
    Node* node = get_node(node_id, time);
    return node ? node->distance : -1;
}

Path ResumableSpaceTimeDijkstra::find_path(int node_id) {
    return find_path(node_id, -1);
}

Path ResumableSpaceTimeDijkstra::find_path(int node_id, int time) {
    Node* node = get_node(node_id, time);
    return node ? reconstruct_path(node) : Path{};
}

ResumableSpaceTimeDijkstra::Node* ResumableSpaceTimeDijkstra::get_node(int node_id, int time) {
    if (is_stale())
        reset();

    Node* node = nullptr;
    if (time < 0) {
        for (int t = 0; t <= time_horizon_; t++) {
            auto it = nodes_.find(state_key(node_id, t));
            if (it == nodes_.end() || !it->second.closed)
                continue;
            if (!node || it->second.distance < node->distance)
                node = &it->second;
        }
    }
    else {
        auto it = nodes_.find(state_key(node_id, time));
        if (it != nodes_.end() && it->second.closed)
            node = &it->second;
    }

    return node ? node : search(node_id, time);
}

ResumableSpaceTimeDijkstra::Node* ResumableSpaceTimeDijkstra::search(int goal, int time) {

    auto process_node = [&] (int node_id, double cost, Node* current) {
        int next_time = current->time + 1;
        double distance = current->distance + cost;

        auto [it, inserted] = nodes_.try_emplace(
            state_key(node_id, next_time), current, node_id, next_time, distance
        );
        Node& node = it->second;
        if (!inserted) {
            if (distance >= node.distance)
                return;
            node.distance = distance;
            node.parent = current;
        }
        openset_.push({distance, &node});
    };

    while (!openset_.empty()) {
        auto [distance, current] = openset_.top();
        openset_.pop();

        int t = current->time;
        int n = current->node_id;

        if (current->closed)
            continue;

        // expand node
        if (t < time_horizon_) {
            const auto moves = env->neighbors(n, neighbor_buffer_, false, true);
            if (!rt_) {
                for (const auto& [node_id, cost] : moves)
                    process_node(node_id, cost, current);
            }
            else {
                const auto& reserved_edges = rt_->get_reserved_edges(t, n);
                for (const auto& [node_id, cost] : moves) {
                    if (!reserved_edges.contains(node_id) && !rt_->is_reserved(t + 1, node_id))
                        process_node(node_id, cost, current);
                }
            }
        }

        current->closed = true;

        if (n == goal)
            if (time < 0 || t == time) {
                return current;
            }
        }

    return nullptr;
}

void ResumableSpaceTimeDijkstra::print_node(Node& node) {
    cout << "Node(" << env->node_to_string(node.node_id);
    cout << ", time=" << node.time << ", distance=" << node.distance;
    cout << ", closed=" << node.closed << ")" << endl;
}

Path ResumableSpaceTimeDijkstra::reconstruct_path(Node* node) {
    Path path = {node->node_id};
    while (node->parent != nullptr) {
        node = node->parent;
        path.push_back(node->node_id);
    }
    std::ranges::reverse(path);
    return path;
}
