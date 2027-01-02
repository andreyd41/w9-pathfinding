#include "include/dfs.h"


DFS::DFS(Env* env) : env(env) {
    came_from_.resize(env->size(), -1);
}

void DFS::clear() {
    std::ranges::fill(came_from_, -1);
}

vector<int> DFS::reconstruct_path(int start, int end) {
    int p = end;
    vector<int> path = {p};
    while (p != start) {
        p = came_from_[p];
        path.push_back(p);
    }
    std::ranges::reverse(path);
    return path;
}

vector<int> DFS::find_path(int start, int end) {
    // there is no guarantee that it will return the shortest path.
    
    if (start == end)
        return {start};

    clear();
    
    vector<int> stack = {start};
    NeighborBuffer buffer;
    while (!stack.empty()) {
        int x = stack.back();
        stack.pop_back();
        for (const auto& [n, cost] : env->neighbors(x, buffer)) {
            if (came_from_[n] < 0) {
                came_from_[n] = x;
                if (n == end)
                    return reconstruct_path(start, end);
                stack.push_back(n);
            }
        }
    }
    return {};
}
