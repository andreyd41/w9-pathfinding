#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <unordered_set>
#include <utility>

#include "include/lacam.h"


LaCAM::Node::Node(vector<int>&& agent_positions, vector<double>&& agent_priorities)
    : positions(std::move(agent_positions)), priorities(std::move(agent_priorities)),
      agent_order(positions.size()) {
    std::iota(agent_order.begin(), agent_order.end(), 0);
    std::sort(agent_order.begin(), agent_order.end(), [this](int a, int b) {
        return priorities[a] > priorities[b];
    });
}

LaCAM::LaCAM(Env* env) : LaCAM(env, -1) {
}

LaCAM::LaCAM(Env* env, int seed) : env(env) {
    set_seed(seed);
}

void LaCAM::set_seed(int seed) {
    if (seed >= 0)
        rng_.seed(seed);
    else
        rng_.seed(std::random_device{}());
}

vector<Path> LaCAM::mapf(vector<int> starts, vector<int> goals) {
    return mapf(std::move(starts), std::move(goals), 100);
}

vector<Path> LaCAM::mapf(vector<int> starts, vector<int> goals, int max_length, double max_time) {
    assert(starts.size() == goals.size());

    if (std::unordered_set<int>(starts.begin(), starts.end()).size() != starts.size())
        return {};
    if (std::unordered_set<int>(goals.begin(), goals.end()).size() != goals.size())
        return {};

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(max_time);
    auto check_timeout = [&]() {
        if (std::chrono::steady_clock::now() >= deadline) {
            rrs_.clear();
            throw timeout_exception("Timeout");
        }
    };

    const size_t num_agents = starts.size();
    rrs_.clear();
    rrs_.reserve(num_agents);
    for (size_t i = 0; i < num_agents; ++i) {
        check_timeout();
        rrs_.emplace_back(env, goals[i], true);
        const double distance = rrs_.back().distance(starts[i]);
        if (distance < 0 || distance > max_length) {
            rrs_.clear();
            return {};
        }
    }

    vector<double> priorities(num_agents);
    for (size_t i = 0; i < num_agents; ++i)
        priorities[i] = static_cast<double>(i) / num_agents;
    std::shuffle(priorities.begin(), priorities.end(), rng_);

    // The DFS stack is also the path from the start to the current configuration.
    vector<Node> stack;
    stack.emplace_back(std::move(starts), std::move(priorities));
    std::unordered_map<vector<int>, int, SpaceHash> best_depth;
    best_depth.emplace(stack.back().positions, 0);

    while (!stack.empty()) {
        check_timeout();
        Node& node = stack.back();
        if (node.positions == goals)
            break;

        const int depth = static_cast<int>(stack.size() - 1);
        if (depth >= max_length || node.constraints.empty()) {
            stack.pop_back();
            continue;
        }

        Constraints constraints = std::move(node.constraints.front());
        node.constraints.pop_front();
        add_next_constraints(node, constraints);

        vector<int> next_positions = pibt(node, constraints);
        if (next_positions.empty())
            continue;

        // A shorter route to a known configuration leaves more steps before max_length.
        auto [it, inserted] = best_depth.try_emplace(next_positions, depth + 1);
        if (!inserted) {
            if (it->second <= depth + 1)
                continue;
            it->second = depth + 1;
        }

        vector<double> next_priorities = node.priorities;
        for (size_t i = 0; i < num_agents; ++i) {
            if (next_positions[i] == goals[i])
                next_priorities[i] -= std::floor(next_priorities[i]);
            else
                next_priorities[i] += 1;
        }
        stack.emplace_back(std::move(next_positions), std::move(next_priorities));
    }
    rrs_.clear();

    if (stack.empty())
        return {};

    vector<Path> paths(num_agents);
    for (const Node& node : stack) {
        for (size_t i = 0; i < num_agents; ++i)
            paths[i].push_back(node.positions[i]);
    }
    for (Path& path : paths) {
        while (path.size() > 1 && path[path.size() - 2] == path.back())
            path.pop_back();
    }
    return paths;
}

void LaCAM::add_next_constraints(Node& node, const Constraints& constraints) {
    if (constraints.size() == node.agent_order.size())
        return;

    const int agent = node.agent_order[constraints.size()];
    const int position = node.positions[agent];
    auto neighbors = env->get_neighbors(position);
    neighbors.emplace_back(position, 0);  // LaCAM always allows waiting.
    std::shuffle(neighbors.begin(), neighbors.end(), rng_);

    for (const auto& [destination, cost] : neighbors) {
        Constraints& child = node.constraints.emplace_back(constraints);
        child.emplace(agent, destination);
    }
}

vector<int> LaCAM::pibt(const Node& node, const Constraints& constraints) {
    struct Occupancy {
        int agent = -1;         // Agent at this vertex at time t, or -1 if empty.
        bool reserved = false;  // Whether this vertex is reserved for time t+1.
    };

    vector<int> next_positions(node.positions.size(), -1);
    std::unordered_map<int, Occupancy> occupancy;
    occupancy.reserve(2 * node.positions.size());
    for (int agent : node.agent_order)
        occupancy[node.positions[agent]].agent = agent;

    const bool edge_collision = env->edge_collision();
    auto reserve = [&](int agent, int destination) {
        Occupancy& target = occupancy[destination];
        if (target.reserved)
            return false;

        if (
            edge_collision && target.agent != -1 
            && next_positions[target.agent] == node.positions[agent]
        )
            return false;

        target.reserved = true;
        next_positions[agent] = destination;
        return true;
    };

    // Constrained moves take precedence over all inherited priorities.
    for (const auto& [agent, destination] : constraints) {
        if (!reserve(agent, destination) || rrs_[agent].distance(destination) < 0)
            return {};
    }

    auto plan = [&](auto&& self, int agent) -> bool {
        const int position = node.positions[agent];
        vector<pair<double, int>> candidates;
        auto add_candidate = [&](int destination) {
            const double distance = rrs_[agent].distance(destination);
            if (distance < 0)
                return;

            const double tie_breaker = 0.5 * rng_() / rng_.max();
            candidates.emplace_back(distance + tie_breaker, destination);
        };

        for (const auto& [destination, cost] : env->get_neighbors(position)) {
            if (destination != position)
                add_candidate(destination);
        }
        add_candidate(position);  // Wait.
        std::sort(candidates.begin(), candidates.end());

        for (const auto& [score, destination] : candidates) {
            if (!reserve(agent, destination))
                continue;

            // The occupant inherits this agent's priority and must move first.
            const int other = occupancy[destination].agent;
            if (other != -1 && next_positions[other] == -1 && !self(self, other)) {
                // The occupant stays, so its vertex remains reserved.
                next_positions[agent] = -1;
                continue;
            }
            return true;
        }

        next_positions[agent] = position;
        return false;
    };

    for (int agent : node.agent_order) {
        if (next_positions[agent] == -1 && !plan(plan, agent))
            return {};
    }
    return next_positions;
}
