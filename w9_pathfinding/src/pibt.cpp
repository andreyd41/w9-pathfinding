#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>
#include <unordered_set>
#include <utility>

#include "include/pibt.h"


PIBT::PIBT(Env* env) : PIBT(env, -1) {
}

PIBT::PIBT(Env* env, int seed) : env(env) {
    set_seed(seed);
}

void PIBT::set_seed(int seed) {
    if (seed >= 0) {
        rng_.seed(seed);
    } else {
        std::random_device rd;
        rng_.seed(rd());
    }
}

vector<Path> PIBT::mapf(vector<int> starts, vector<int> goals) {
    return mapf(std::move(starts), std::move(goals), 100);
}

vector<Path> PIBT::mapf(vector<int> starts, vector<int> goals, int max_length) {
    assert(starts.size() == goals.size());

    if (std::unordered_set<int>(starts.begin(), starts.end()).size() != starts.size())
        return {};
    if (std::unordered_set<int>(goals.begin(), goals.end()).size() != goals.size())
        return {};

    pos_ = std::move(starts);
    goals_ = std::move(goals);
    num_agents_ = pos_.size();
    next_pos_.assign(num_agents_, -1);
    occupancy_.assign(env->size(), {});

    priority_.resize(num_agents_);
    for (size_t i = 0; i < num_agents_; ++i)
        priority_[i] = static_cast<double>(i) / num_agents_;
    std::shuffle(priority_.begin(), priority_.end(), rng_);

    rrs_.clear();
    rrs_.reserve(num_agents_);
    vector<Path> paths(num_agents_);
    for (size_t i = 0; i < num_agents_; ++i) {
        rrs_.emplace_back(env, goals_[i], true);
        paths[i].push_back(pos_[i]);
    }

    for (int time = 0; time < max_length && pos_ != goals_; ++time) {
        step();
        for (size_t i = 0; i < num_agents_; ++i) {
            paths[i].push_back(next_pos_[i]);
            occupancy_[pos_[i]].agent = -1;
            occupancy_[next_pos_[i]].reserved = false;
        }

        pos_.swap(next_pos_);
        std::fill(next_pos_.begin(), next_pos_.end(), -1);
    }
    rrs_.clear();

    if (pos_ != goals_)
        return {};

    for (Path& path : paths) {
        while (path.size() > 1 && path[path.size() - 2] == path.back())
            path.pop_back();
    }
    return paths;
}

void PIBT::step() {
    std::priority_queue<std::pair<double, int>> agents;
    for (size_t i = 0; i < num_agents_; ++i) {
        occupancy_[pos_[i]].agent = i;
        if (pos_[i] == goals_[i])
            priority_[i] -= std::floor(priority_[i]);
        else
            priority_[i] += 1;
        agents.emplace(priority_[i], i);
    }

    while (!agents.empty()) {
        const int i = agents.top().second;
        agents.pop();

        if (next_pos_[i] == -1)
            pibt(i);
    }
}

bool PIBT::pibt(int i) {
    const int position = pos_[i];

    using Candidate = std::pair<double, int>;
    std::priority_queue<Candidate, vector<Candidate>, std::greater<Candidate>> neighbors;
    auto add_candidate = [&](int node_id) {
        const double distance = rrs_[i].distance(node_id);
        // Reverse BFS returns -1 when the goal is unreachable from this neighbor.
        if (distance < 0)
            return;

        // Break ties randomly.
        const double tie_breaker = 0.5 * rng_() / rng_.max();
        neighbors.emplace(distance + tie_breaker, node_id);
    };

    add_candidate(position);  // PIBT always allows waiting.
    for (const auto& [node_id, cost] : env->get_neighbors(position)) {
        if (node_id != position)
            add_candidate(node_id);
    }

    const bool edge_collision = env->edge_collision();

    while (!neighbors.empty()) {
        const int node_id = neighbors.top().second;
        neighbors.pop();

        Occupancy& target = occupancy_[node_id];

        // Avoid vertex collision
        if (target.reserved)
            continue;

        const int j = target.agent;

        // Avoid swap collision
        if (edge_collision && j != -1 && next_pos_[j] == position)
            continue;

        // Reserve node
        target.reserved = true;
        next_pos_[i] = node_id;

        // Priority inheritance
        if (j != -1 && next_pos_[j] == -1 && !pibt(j)) {
            // The blocking agent stays at node_id, so it keeps the reservation.
            next_pos_[i] = -1;
            continue;
        }

        return true;
    }

    occupancy_[position].reserved = true;
    next_pos_[i] = position;
    return false;
}
