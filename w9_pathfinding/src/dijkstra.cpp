#include "include/dijkstra.h"


Dijkstra::Dijkstra(Env* env) : env(env) {
    nodes_.resize(env->size());
}

void Dijkstra::clear() {
    for (Node &node : nodes_)
        node.clear();
}

vector<int> Dijkstra::reconstruct_path(int start, int end) {
    int p = end;
    vector<int> path = {p};
    while (p != start) {
        p = nodes_[p].parent;
        path.push_back(p);
    }
    std::ranges::reverse(path);
    return path;
}

vector<int> Dijkstra::find_path(int start, int end) {
    clear();

    Queue openset; 

    nodes_[start].distance = 0;
    openset.push({0, start});

    NeighborBuffer buffer;
    while (!openset.empty()) {
        key top = openset.top();
        openset.pop();

        double distance = nodes_[top.second].distance;
        if (top.first > distance)
            continue;

        if (top.second == end) {
            return reconstruct_path(start, end);
        }

        for (const auto& [n, cost] : env->neighbors(top.second, buffer)) {
            double total_cost = distance + cost;
            Node &node = nodes_[n];
            if (node.distance < 0 || node.distance > total_cost) {
                node.distance = total_cost;
                node.parent = top.second;
                openset.push({total_cost, n});
            }
        }
    }

    return {};
}
