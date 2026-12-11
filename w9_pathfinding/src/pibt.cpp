#include <algorithm>
#include <functional>
#include <queue>
#include <unordered_set>
#include <utility>

#include "include/pibt.h"


class PIBT::ResumableBFS {
    public:
        ResumableBFS(Env* env, int start, const std::unordered_set<int>& reserved_nodes)
            : env_(env), start_(start), reserved_nodes_(reserved_nodes) {
            reset();
        }

        void reset() {
            distances_.assign(env_->size(), -1);
            distances_[start_] = 0;
            frontier_ = {};
            frontier_.push(start_);
        }

        int distance(int node_id) {
            while (distances_[node_id] < 0 && !frontier_.empty()) {
                const int current = frontier_.front();
                frontier_.pop();
                const int next_distance = distances_[current] + 1;

                // Generate legal moves before filtering out reserved vertices.
                for (const auto& [neighbor, cost] : env_->get_neighbors(current, true)) {
                    if (distances_[neighbor] >= 0 || reserved_nodes_.count(neighbor))
                        continue;

                    distances_[neighbor] = next_distance;
                    frontier_.push(neighbor);
                }
            }
            return distances_[node_id];
        }

    private:
        Env* env_;
        int start_;
        const std::unordered_set<int>& reserved_nodes_;
        vector<int> distances_;
        std::queue<int> frontier_;
};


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
    return mapf(std::move(starts), std::move(goals), 100, nullptr);
}

vector<Path> PIBT::mapf(
    vector<int> starts,
    vector<int> goals,
    int max_length,
    const ReservationTable *rt
) {
    assert(starts.size() == goals.size());

    int min_time = 0;
    vector<pair<int, int>> permanent_reservations;
    if (rt && !rt->empty()) {
        const auto& semi_static_constraints = rt->get_semi_static_constraints();
        for (int goal : goals) {
            // Agents must be able to stay at their goals after their paths end.
            if (semi_static_constraints.count(goal))
                return {};
            min_time = std::max(min_time, rt->last_time_reserved(goal));
        }
        if (min_time > max_length)
            return {};

        for (const auto& [node, time] : semi_static_constraints)
            permanent_reservations.emplace_back(time, node);
        std::sort(permanent_reservations.rbegin(), permanent_reservations.rend());
    }

    pos_ = std::move(starts);
    goals_ = std::move(goals);
    num_agents_ = pos_.size();
    next_pos_.assign(num_agents_, -1);

    epsilon_.resize(num_agents_);
    for (size_t i = 0; i < num_agents_; ++i)
        epsilon_[i] = static_cast<double>(i) / num_agents_;
    std::shuffle(epsilon_.begin(), epsilon_.end(), rng_);
    priority_ = epsilon_;

    std::unordered_set<int> reserved_nodes;

    vector<ResumableBFS> rrs;
    rrs.reserve(num_agents_);
    vector<Path> paths(num_agents_);
    for (size_t i = 0; i < num_agents_; ++i) {
        if (rt && rt->is_reserved(0, pos_[i]))
            return {};
        rrs.emplace_back(env, goals_[i], reserved_nodes);
        paths[i].push_back(pos_[i]);
    }

    for (int time = 0; time < max_length; ++time) {
        if (time >= min_time && pos_ == goals_)
            break;

        // Refresh goal distances when a permanent reservation takes effect.
        if (!permanent_reservations.empty() && permanent_reservations.back().first <= time + 1) {
            do {
                reserved_nodes.insert(permanent_reservations.back().second);
                permanent_reservations.pop_back();
            } while (!permanent_reservations.empty() && permanent_reservations.back().first <= time + 1);
            for (auto& search : rrs)
                search.reset();
        }

        step(time, rt, rrs);
        for (size_t i = 0; i < num_agents_; ++i) {
            if (next_pos_[i] == -1)
                return {};
            paths[i].push_back(next_pos_[i]);
        }

        pos_.swap(next_pos_);
        std::fill(next_pos_.begin(), next_pos_.end(), -1);
    }

    if (pos_ != goals_)
        return {};

    for (Path& path : paths) {
        while (path.size() > 1 && path[path.size() - 2] == path.back())
            path.pop_back();
    }
    return paths;
}

void PIBT::step(int time, const ReservationTable *rt, vector<ResumableBFS>& rrs) {
    occupied_.clear();
    std::priority_queue<std::pair<double, int>> agents;
    for (size_t i = 0; i < num_agents_; ++i) {
        occupied_.emplace(pos_[i], i);
        if (pos_[i] == goals_[i])
            priority_[i] = epsilon_[i];
        else
            priority_[i] += 1;
        agents.emplace(priority_[i], i);
    }

    while (!agents.empty()) {
        const int i = agents.top().second;
        agents.pop();

        if (next_pos_[i] == -1)
            pibt(i, time, rt, rrs);
    }
}

bool PIBT::pibt(int i, int time, const ReservationTable *rt, vector<ResumableBFS>& rrs) {
    const int position = pos_[i];
    using Candidate = std::pair<double, int>;
    std::priority_queue<Candidate, vector<Candidate>, std::greater<Candidate>> neighbors;
    bool wait_available = false;
    for (const auto& [node_id, cost] : env->get_neighbors(position, false, true)) {
        if (rt && (rt->is_reserved_edge(time, position, node_id) || rt->is_reserved(time + 1, node_id)))
            continue;

        if (node_id == position)
            wait_available = true;

        const int distance = rrs[i].distance(node_id);
        // Reverse BFS returns -1 when the goal is unreachable from this neighbor.
        if (distance < 0)
            continue;

        // Break ties randomly.
        const double tie_breaker = 0.5 * rng_() / rng_.max();
        neighbors.emplace(distance + tie_breaker, node_id);
    }

    const bool edge_collision = env->edge_collision();

    while (!neighbors.empty()) {
        const int node_id = neighbors.top().second;
        neighbors.pop();

        // Avoid vertex collision
        if (std::find(next_pos_.begin(), next_pos_.end(), node_id) != next_pos_.end())
            continue;

        const int j = occupied_.count(node_id) ? occupied_.at(node_id) : -1;

        // Avoid swap collision
        if (edge_collision && j != -1 && next_pos_[j] == position)
            continue;

        // Reserve node
        next_pos_[i] = node_id;

        // Priority inheritance
        if (j != -1 && next_pos_[j] == -1 && !pibt(j, time, rt, rrs)) {
            next_pos_[i] = -1;
            continue;
        }

        return true;
    }

    next_pos_[i] = wait_available ? position : -1;
    return false;
}
