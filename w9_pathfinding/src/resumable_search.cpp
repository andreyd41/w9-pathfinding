#include "include/resumable_search.h"


ResumableBFS::ResumableBFS(Env* env, int start, bool reverse) : ResumableSearch(env, start, reverse) {
    reset();
}

void ResumableBFS::reset_search() {
    nodes_.assign(env->size(), Node());
    openset_ = {};
    openset_.push(start_);
    nodes_[start_].distance = 0;
}

double ResumableBFS::distance(int node_id) {
    if (is_stale())
        reset();

    Node& node = nodes_[node_id];
    if (node.distance < 0)
        search(node_id);

    return node.distance;
}

Path ResumableBFS::reconstruct_path(int node_id) {
    int p = node_id;
    Path path;
    while (p >= 0) {
        path.push_back(p);
        p = nodes_[p].parent;
    }
    std::ranges::reverse(path);
    return path;
}

Path ResumableBFS::find_path(int node_id) {
    if (distance(node_id) >= 0)
        return reconstruct_path(node_id);

    return {};
}

void ResumableBFS::search(int node_id) {
    while (!openset_.empty()) {
        int current_id = openset_.front();
        openset_.pop();

        Node& current = nodes_[current_id];

        for (const auto& [n, cost] : env->neighbors(current_id, neighbor_buffer_, reverse_)) {
            Node &node = nodes_[n];
            if (node.distance < 0) {
                node.parent = current_id;
                node.distance = current.distance + 1;
                openset_.push(n);
            }
        }

        if (current_id == node_id)
            return;
    }
}

ResumableAStar::ResumableAStar(Env* env, int start, bool reverse) : ResumableSearch(env, start, reverse) {
    reset();
}

void ResumableAStar::reset_search() {
    end_ = -1;
    nodes_.assign(env->size(), Node());
    openset_ = {};
    openset_.push({0, start_});
    nodes_[start_].distance = 0;
}

double ResumableAStar::distance(int node_id) {
    if (is_stale())
        reset();

    Node& node = nodes_[node_id];
    if (!node.closed)
        search(node_id);

    return node.distance;
}

Path ResumableAStar::reconstruct_path(int node_id) {
    int p = node_id;
    Path path;
    while (p >= 0) {
        path.push_back(p);
        p = nodes_[p].parent;
    }
    std::ranges::reverse(path);
    return path;
}

Path ResumableAStar::find_path(int node_id) {
    if (distance(node_id) >= 0)
        return reconstruct_path(node_id);

    return {};
}

void ResumableAStar::search(int node_id) {
    if (end_ == -1)
        end_ = node_id;

    while (!openset_.empty()) {
        key top = openset_.top();
        openset_.pop();

        int current_id = top.second;
        Node& current = nodes_[current_id];

        if (current.closed)
            continue;

        current.closed = true;

        for (const auto& [n, cost] : env->neighbors(current_id, neighbor_buffer_, reverse_)) {
            Node &node = nodes_[n];
            double new_distance = current.distance + cost;
            if (node.distance < 0) {
                node.f = new_distance + env->estimate_distance(n, end_);
                node.distance = new_distance;
                node.parent = current_id;
                openset_.push({node.f, n});
            }
            else if (node.distance > new_distance) {
                node.f = node.f - node.distance + new_distance;
                node.distance = new_distance;
                node.parent = current_id;
                openset_.push({node.f, n});
            }
        }

        if (current_id == node_id)
            return;
    }

    Node& node = nodes_[node_id];
    node.closed = true;
}

ResumableDijkstra::ResumableDijkstra(Env* env, int start, bool reverse) : ResumableSearch(env, start, reverse) {
    reset();
}

void ResumableDijkstra::reset_search() {
    nodes_.assign(env->size(), Node());
    openset_ = {};
    openset_.push({0, start_});
    nodes_[start_].distance = 0;
}

double ResumableDijkstra::distance(int node_id) {
    if (is_stale())
        reset();

    Node& node = nodes_[node_id];
    if (!node.closed)
        search(node_id);

    return node.distance;
}

Path ResumableDijkstra::reconstruct_path(int node_id) {
    int p = node_id;
    Path path;
    while (p >= 0) {
        path.push_back(p);
        p = nodes_[p].parent;
    }
    std::ranges::reverse(path);
    return path;
}

Path ResumableDijkstra::find_path(int node_id) {
    if (distance(node_id) >= 0)
        return reconstruct_path(node_id);

    return {};
}

void ResumableDijkstra::search(int node_id) {
    while (!openset_.empty()) {
        key top = openset_.top();
        openset_.pop();

        int current_id = top.second;
        Node& current = nodes_[current_id];

        if (current.closed)
            continue;

        current.closed = true;

        for (const auto& [n, cost] : env->neighbors(current_id, neighbor_buffer_, reverse_)) {
            Node &node = nodes_[n];
            double new_distance = current.distance + cost;
            if (node.distance < 0 || node.distance > new_distance) {
                node.distance = new_distance;
                node.parent = current_id;
                openset_.push({new_distance, n});
            }
        }

        if (current_id == node_id)
            return;
    }

    Node& node = nodes_[node_id];
    node.closed = true;
}
