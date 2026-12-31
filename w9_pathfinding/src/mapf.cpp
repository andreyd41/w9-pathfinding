#include <unordered_set>

#include "include/mapf.h"


bool has_vertex_collision(const vector<int>& positions) {
    std::unordered_set<int> occupied;
    occupied.reserve(positions.size());
    for (int position : positions) {
        if (!occupied.insert(position).second)
            return true;
    }
    return false;
}

bool has_collision(const vector<int>& positions, const vector<int>& next_positions, bool edge_collision) {
    std::unordered_map<int, int> node_to_agent;
    for (size_t i = 0; i < next_positions.size(); i++) {
        int node_id = next_positions[i];
        if (node_to_agent.contains(node_id)) {
            // vertex conflict
            return true;
        }
        else
            node_to_agent[node_id] = i;
    }

    if (edge_collision) {
        for (size_t i = 0; i < positions.size(); i++) {
            int p = positions[i];
            int next_p = next_positions[i];
            if (p == next_p)
                continue;
            if (node_to_agent.contains(p) && positions[node_to_agent[p]] == next_p) {
                // edge conflict
                return true;
            }
        }
    }

    return false;
}
