#include <ranges>

#include "include/components.h"


void dfs_with_order_(Env* env, vector<bool> &visited, vector<int> &order, int start) {
    visited[start] = true;
    for (auto& [n, cost] : env->get_neighbors(start, true)) {
        if (!visited[n])
            dfs_with_order_(env, visited, order, n);
    }
    order.push_back(start);
}


vector<int> dfs_sort_(Env* env) {
    int env_size = env->size();

    vector<bool> visited(env_size, false);
    vector<int> order;

    for (int start : std::views::iota(0, env_size)) {
        if (!visited[start])
            dfs_with_order_(env, visited, order, start);
    }

    return order;
}


vector<int> find_component_(Env* env, vector<bool> &visited, int start) {
    visited[start] = true;
    vector<int> component = {start};

    vector<int> stack = {start};
    while (!stack.empty()) {
        int x = stack.back();
        stack.pop_back();
        for (auto& [n, cost] : env->get_neighbors(x)) {
            if (!visited[n]) {
                visited[n] = true;
                component.push_back(n);
                stack.push_back(n);
            }
        }
    }

    return component;
}


vector<vector<int>> find_scc(Env* env) {
    // Kosaraju's algorithm

    const vector<int> order = dfs_sort_(env);

    int env_size = env->size();
    vector<bool> visited(env_size, false);
    vector<vector<int>> scc;

    for (int start : std::views::reverse(order)) {
        if (!visited[start])
            scc.push_back(find_component_(env, visited, start));
    }

    return scc;
} 


vector<vector<int>> find_components(Env* env) {

    int env_size = env->size();
    vector<bool> visited(env_size, false);
    vector<vector<int>> components;

    for (int start : std::views::iota(0, env_size)) {
        if (!visited[start])
            components.push_back(find_component_(env, visited, start));
    }

    return components;
}
