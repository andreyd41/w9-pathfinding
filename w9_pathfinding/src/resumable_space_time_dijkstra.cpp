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
    nodes_.emplace(start_, Node(nullptr, start_, 0, 0));
    openset_.push({0, &nodes_.at(start_)});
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
            auto it = nodes_.find(node_id + t * env_size_);
            if (it == nodes_.end() || !it->second.closed)
                continue;
            if (!node || it->second.distance < node->distance)
                node = &it->second;
        }
    }
    else {
        auto it = nodes_.find(node_id + time * env_size_);
        if (it != nodes_.end() && it->second.closed)
            node = &it->second;
    }

    return node ? node : search(node_id, time);
}

ResumableSpaceTimeDijkstra::Node* ResumableSpaceTimeDijkstra::search(int goal, int time) {

    auto process_node = [&] (int node_id, double cost, Node* current) {
        int next_time = current->time + 1;
        double distance = current->distance + cost;

        int st = node_id + next_time * env_size_;
        if (!nodes_.count(st)) {
            nodes_.emplace(st, Node(current, node_id, next_time, distance));
            openset_.push({distance, &nodes_.at(st)});
        }
        else if (nodes_.at(st).distance > distance) {
            Node& n = nodes_.at(st);
            n.distance = distance;
            n.parent = current;
            openset_.push({distance, &n});
        }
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
            if (!rt_) {
                for (auto &[node_id, cost] : env->get_neighbors(n, false, true))
                    process_node(node_id, cost, current);
            }
            else {
                auto reserved_edges = rt_->get_reserved_edges(t, n);
                for (auto &[node_id, cost] : env->get_neighbors(n, false, true)) {
                    if (!reserved_edges.count(node_id) && !rt_->is_reserved(t + 1, node_id))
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
    std::reverse(path.begin(), path.end());
    return path;
}
