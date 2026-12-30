#include <algorithm>

#include "include/gcbs.h"

namespace {

bool paths_conflict(const Path& first, const Path& second, bool edge_collision) {
    if (first.front() == second.front())
        return true;

    const size_t shared_length = std::min(first.size(), second.size());
    for (size_t time = 1; time < shared_length; ++time) {
        if (first[time] == second[time])
            return true;

        if (edge_collision && first[time - 1] == second[time] && second[time - 1] == first[time])
            return true;
    }

    // The agent with the shorter path stays at its goal.
    const bool first_is_shorter = first.size() < second.size();
    const Path& longer = first_is_shorter ? second : first;
    const int occupied_goal = first_is_shorter ? first.back() : second.back();
    return std::find(longer.begin() + shared_length, longer.end(), occupied_goal) != longer.end();
}

}

GCBS::SharedPath GCBS::make_solution(Path&& path) {
    // GCBS ranks nodes by conflict count, so it never needs the path cost.
    return std::make_shared<const AgentPath>(std::move(path), 0.0);
}

double GCBS::high_level_heuristics(CTNode &ct_node) {
    const auto& paths = ct_node.solutions;
    const bool edge_collision = env->edge_collision();

    // Barer et al.'s h3 counts each conflicting agent pair once.
    size_t conflicting_pairs = 0;
    for (size_t agent = 0; agent < paths.size(); ++agent) {
        for (size_t other = 0; other < agent; ++other)
            conflicting_pairs += paths_conflict(paths[agent]->path, paths[other]->path, edge_collision);
    }

    return conflicting_pairs;
}
