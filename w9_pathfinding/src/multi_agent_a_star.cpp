#include <chrono>

#include "include/multi_agent_a_star.h"

using std::chrono::duration;
using std::chrono::high_resolution_clock;


maas::MultiAgentAStar::MultiAgentAStar(Env* env) : env(env) {
}

vector<Path> maas::MultiAgentAStar::mapf(vector<int> starts, vector<int> goals) {
    return mapf(starts, goals, 100, 1.0, true, nullptr);
}

vector<Path> maas::MultiAgentAStar::mapf(
    vector<int> starts,
    vector<int> goals,
    int max_length,
    double max_time,
    bool operator_decomposition,
    const ReservationTable *rt
) {
    assert(starts.size() == goals.size());

    if (starts.empty() || has_vertex_collision(starts) || has_vertex_collision(goals))
        return {};

    vector<Path> paths;
    if (!operator_decomposition) {
        AStarSolver solver(env, starts, goals, rt);
        paths = solver.find_paths(max_length, max_time);
    }
    else {
        AStarODSolver solver(env, starts, goals, rt);
        paths = solver.find_paths(max_length, max_time);
    }

    return paths;
}

maas::AStarSolver::AStarSolver(Env* env, vector<int>& starts, vector<int>& goals, const ReservationTable* rt) :
    env_(env), rt_(rt) {

    SpaceTimeAStar st_a_star(env_);

    agents_.reserve(starts.size());
    for (size_t agent_id = 0; agent_id < starts.size(); agent_id++) {
        int start = starts[agent_id];
        int goal = goals[agent_id];
        auto rrs = st_a_star.reverse_resumable_search(goal);

        double goal_pause_cost = -1;
        for (const auto& [node_id, cost] : env->neighbors(goal, neighbor_buffer_, false, true)) {
            if (node_id == goal) {
                if (goal_pause_cost == -1 || cost < goal_pause_cost)
                    goal_pause_cost = cost;
            }
        }

        agents_.emplace_back(start, goal, std::move(rrs), goal_pause_cost);
    }

    num_agents_ = agents_.size();
}

vector<Path> maas::AStarSolver::find_paths(int max_length, double max_time) {
    auto begin_time = high_resolution_clock::now();

    Queue openset;
    tree_.clear();
    tree_.reserve(env_->size());
    std::unordered_map<std::vector<int>, double, SpaceHash> node_to_distance;

    bool edge_collision = env_->edge_collision();
    bool dynamic_obstacles = false;
    int min_search_depth = 0;
    if (rt_ && !rt_->empty()) {
        dynamic_obstacles = true;
        for (Agent& a : agents_)
            min_search_depth = std::max(min_search_depth, rt_->last_time_reserved(a.goal));
    }

    {
        vector<int> start;
        for (Agent& agent : agents_)
            start.push_back(agent.start);

        double h = heuristic(start);
        if (h == -1)
            return {};

        if (!dynamic_obstacles)
            node_to_distance[to_hash(start, -1)] = 0;
        int root_id = create_node(-1, 0, 0, std::move(start));
        openset.push({h, root_id});
    }

    while (!openset.empty()) {
        auto [f, node_id] = openset.top();
        openset.pop();

        const Node& node = tree_[node_id];
        const int time = node.time;
        const double distance = node.distance;

        if (time >= min_search_depth && is_goal(node.positions))
            return reconstruct_paths(node_id);

        if (time >= max_length)
            continue;

        vector<vector<pair<int, double>>> neighbors = get_neighbors(node);
        vector<pair<int, double>> combination;
        vector<int> indices;

        int counter = 0;
        while (generate_next_combination(neighbors, combination, indices)) {

            if (counter % 1000 == 0) {
                if (duration<double>(high_resolution_clock::now() - begin_time).count() > max_time)
                    throw timeout_exception("Timeout");
            }

            counter++;

            double cost = 0;
            vector<int> new_positions(num_agents_);
            for (int i = 0; i < num_agents_; i++) {
                cost += combination[i].second;
                new_positions[i] = combination[i].first;
            }

            // A previous iteration may have reallocated tree_ in create_node().
            if (has_collision(tree_[node_id].positions, new_positions, edge_collision))
                continue;

            vector<int> key = to_hash(new_positions, node_id);
            if (dynamic_obstacles)
                key.push_back(time);

            double new_distance = distance + cost;
            if (node_to_distance.contains(key) && new_distance >= node_to_distance[key])
                continue;

            double h = heuristic(new_positions);
            if (h < 0)
                continue;

            int new_id = create_node(node_id, time + 1, new_distance, std::move(new_positions));
            openset.push({new_distance + h, new_id});
            node_to_distance[key] = new_distance;
        }
    }

    return {};
}

void maas::AStarSolver::print_node(const Node& node) const {
    cout << "Node " << node.id << " : parent=" << node.parent << " distance=" << node.distance;
    cout << " time=" << node.time << " positions=";
    env_->print_path(node.positions);
}

bool maas::AStarSolver::is_goal(const vector<int>& positions) {
    for (int i = 0; i < num_agents_; i++) {
        if (positions[i] != agents_[i].goal)
            return false;
    }
    return true;
}

vector<vector<pair<int, double>>> maas::AStarSolver::get_neighbors(const Node& node) {
    vector<vector<pair<int, double>>> neighbors(num_agents_);

    int time = node.time;

    for (int i = 0; i < num_agents_; i++) {
        int p = node.positions[i];
        auto &a = agents_[i];

        double mlt_pause_cost = 1;
        double add_moving_cost = 0;
        if (p == a.goal) {
            // We are at a goal position

            // Remaining at the goal is free of cost
            mlt_pause_cost = 0;

            // Moving to another node incurs a penalty,
            // which depends on how many time steps we've spent at the goal.
            int waiting_time = get_waiting_time(node.id, i);
            add_moving_cost = waiting_time * a.goal_pause_cost;

            // If an environment does not allow to do pause action at the goal
            if (a.goal_pause_cost == -1) {
                if (!rt_ || rt_->last_time_reserved(a.goal) <= time) {
                    // We still want an agent to do pause action,
                    // because it is the agent's destination
                    neighbors[i].push_back({p, 0});
                    if (waiting_time > 0) {
                        // But if the agent decide to make pause action
                        // where pause action is not allowed
                        // the agent can't do any other actions
                        continue;
                    }
                }
            }
        }

        const auto moves = env_->neighbors(p, neighbor_buffer_, false, true);
        if (!rt_) {
            for (const auto& [n, cost] : moves) {
                double w = n == p ? cost * mlt_pause_cost : cost + add_moving_cost;
                neighbors[i].push_back({n, w});
            }
        }
        else {
            const auto& reserved_edges = rt_->get_reserved_edges(time, p);
            for (const auto& [n, cost] : moves) {
                if (!reserved_edges.contains(n) && !rt_->is_reserved(time + 1, n)) {
                    double w = n == p ? cost * mlt_pause_cost : cost + add_moving_cost;
                    neighbors[i].push_back({n, w});
                }
            }
        }

        if (neighbors[i].empty()) {
            for (auto& n : neighbors)
                n.clear();
            return neighbors;
        }
    }

    return neighbors;
}

vector<Path> maas::AStarSolver::reconstruct_paths(int node_id) {
    vector<Path> paths(num_agents_);
    while (node_id >= 0) {
        Node& node = tree_.at(node_id);
        for (int i = 0; i < num_agents_; i++)
            paths[i].push_back(node.positions[i]);
        node_id = node.parent;
    }

    for (int i = 0; i < num_agents_; i++) {
        vector<int>& path = paths[i];
        std::ranges::reverse(path);

        int goal = agents_[i].goal;
        while (path.size() > 1 && path.back() == goal && path[path.size() - 2] == goal)
            path.pop_back();
    }
    return paths;
}

int maas::AStarSolver::create_node(int parent, int time, double distance, vector<int>&& positions) {
    int node_id = tree_.size();
    tree_.emplace_back(node_id, parent, time, distance, std::move(positions));
    return node_id;
}

int maas::AStarSolver::get_waiting_time(int node_id, int agent_id) {
    int waiting_time = -1;
    int goal = agents_[agent_id].goal;
    while (node_id >= 0 && tree_[node_id].positions[agent_id] == goal) {
        waiting_time++;
        node_id = tree_[node_id].parent;
    }
    return waiting_time;
}

double maas::AStarSolver::heuristic(vector<int>& positions) {
    double h = 0;
    for (int i = 0; i < num_agents_; i++) {
        double min_distance = agents_[i].rrs->distance(positions[i]);
        if (min_distance < 0)
            return -1;
        h += min_distance;
    }
    return h;
}

vector<int> maas::AStarSolver::to_hash(vector<int>& positions, int parent) {
    vector<int> hash(num_agents_);
    for (int i = 0; i < num_agents_; i++) {
        if (positions[i] != agents_[i].goal)
            hash[i] = positions[i];
        else if (parent >= 0)
            hash[i] = -2 - get_waiting_time(parent, i);
        else
            hash[i] = -1;
    }
    return hash;
}


vector<Path> maas::AStarODSolver::find_paths(int max_length, double max_time) {
    auto begin_time = high_resolution_clock::now();

    Queue openset;
    tree_.clear();
    tree_.reserve(env_->size());
    std::unordered_map<std::vector<int>, double, SpaceHash> node_to_distance;

    bool dynamic_obstacles = false;
    int min_search_depth = 0;
    if (rt_ && !rt_->empty()) {
        dynamic_obstacles = true;
        for (Agent& a : agents_)
            min_search_depth = std::max(min_search_depth, rt_->last_time_reserved(a.goal));
    }

    {
        vector<int> start;
        for (Agent& agent : agents_)
            start.push_back(agent.start);

        double h = heuristic(start);
        if (h == -1)
            return {};

        if (!dynamic_obstacles)
            node_to_distance[to_hash(start, -1)] = 0;
        int root_id = create_node(-1, 0, 0, std::move(start));
        openset.push({h, root_id});
    }

    while (!openset.empty()) {
        auto [f, node_id] = openset.top();
        openset.pop();

        const Node& node = tree_[node_id];
        const int time = node.time;
        const double distance = node.distance;

        int agent_id = time % num_agents_;
        int standard_time = time / num_agents_;

        if (standard_time >= min_search_depth && is_goal(node.positions))
            return reconstruct_paths(node_id);

        if (standard_time >= max_length)
            continue;

        if (duration<double>(high_resolution_clock::now() - begin_time).count() > max_time)
            throw timeout_exception("Timeout");

        int parent = agent_id == 0 ? node_id : node.parent;

        vector<pair<int, double>> neighbors = get_neighbors(node);
        std::unordered_set<int> occupied_nodes = get_occupied_nodes(node);

        for (auto &[n, cost] : neighbors) {
            if (occupied_nodes.contains(n))
                continue;

            // A previous iteration may have reallocated tree_ in create_node().
            vector<int> new_positions = tree_[node_id].positions;
            new_positions[agent_id] = n;

            double new_distance = distance + cost;

            if (agent_id == num_agents_ - 1) {
                vector<int> key = to_hash(new_positions, node_id);
                if (dynamic_obstacles)
                    key.push_back(time);

                if (node_to_distance.contains(key) && new_distance >= node_to_distance[key])
                    continue;

                node_to_distance[key] = new_distance;
            }

            double h = heuristic(new_positions);
            if (h < 0)
                continue;

            int new_id = create_node(parent, time + 1, new_distance, std::move(new_positions));
            openset.push({new_distance + h, new_id});
        }
    }

    return {};
}

maas::AStarODSolver::AStarODSolver(Env* env, vector<int>& starts, vector<int>& goals, const ReservationTable* rt) :
    AStarSolver(env, starts, goals, rt) {
};

vector<pair<int, double>> maas::AStarODSolver::get_neighbors(const Node& node) {
    vector<pair<int, double>> neighbors;

    int agent_id = node.time % num_agents_;
    int time = node.time / num_agents_;
    int p = node.positions[agent_id];
    auto &a = agents_[agent_id];

    double mlt_pause_cost = 1;
    double add_moving_cost = 0;
    if (p == a.goal) {
        // We are at a goal position

        // Remaining at the goal is free of cost
        mlt_pause_cost = 0;

        // Moving to another node incurs a penalty,
        // which depends on how many time steps we've spent at the goal.
        int parent = agent_id == 0 ? node.id : node.parent;
        int waiting_time = get_waiting_time(parent, agent_id);
        add_moving_cost = waiting_time * a.goal_pause_cost;

        // If an environment does not allow to do pause action at the goal
        if (a.goal_pause_cost == -1) {
            if (!rt_ || rt_->last_time_reserved(a.goal) <= time) {
                // We still want an agent to do pause action,
                // because it is the agent's destination
                neighbors.push_back({p, 0});
                if (waiting_time > 0) {
                    // But if the agent decide to make pause action
                    // where pause action is not allowed
                    // the agent can't do any other actions
                    return neighbors;
                }
            }
        }
    }

    const auto moves = env_->neighbors(p, neighbor_buffer_, false, true);
    if (!rt_) {
        for (const auto& [n, cost] : moves) {
            double w = n == p ? cost * mlt_pause_cost : cost + add_moving_cost;
            neighbors.push_back({n, w});
        }
    }
    else {
        int time = node.time / num_agents_;
        const auto& reserved_edges = rt_->get_reserved_edges(time, p);
        for (const auto& [n, cost] : moves) {
            if (!reserved_edges.contains(n) && !rt_->is_reserved(time + 1, n)) {
                double w = n == p ? cost * mlt_pause_cost : cost + add_moving_cost;
                neighbors.push_back({n, w});
            }
        }
    }

    return neighbors;
}

std::unordered_set<int> maas::AStarODSolver::get_occupied_nodes(const Node& node) {
    int agent_id = node.time % num_agents_;

    std::unordered_set<int> occupied_nodes;
    if (agent_id == 0) {
        // no agent has made a move yet
        return occupied_nodes;
    }

    if (node.parent < 0 || !env_->edge_collision()) {
        for (int i = 0; i < agent_id; i++)
            occupied_nodes.insert(node.positions[i]); // vertex conflict
        return occupied_nodes;
    }

    int p = node.positions[agent_id];
    vector<int>& previous_positions = tree_[node.parent].positions;
    for (int i = 0; i < agent_id; i++) {
        occupied_nodes.insert(node.positions[i]); // vertex conflict
        if (node.positions[i] == p)
            occupied_nodes.insert(previous_positions[i]); // edge conflict
    }
    return occupied_nodes;
}
