#include "include/bi_bfs.h" 


BiBFS::BiBFS(Env* env) : env(env) {
    forward_nodes_.resize(env->size());
    backward_nodes_.resize(env->size());
    closedset_.resize(env->size(), 0);
}

void BiBFS::clear() {
    for (int i : workset_) {
        forward_nodes_[i].clear();
        backward_nodes_[i].clear();
        closedset_[i] = 0;
    }
    workset_.clear();
}

vector<int> BiBFS::reconstruct_path(int start, int end) {
    double min_distance = -1;
    int middle_point = -1;
    for (int i : workset_) {
        double d1 = forward_nodes_[i].distance, d2 = backward_nodes_[i].distance;
        if (d1 >= 0 && d2 >= 0) {
            if (min_distance < 0 || min_distance > d1 + d2) {
                min_distance = d1 + d2;
                middle_point = i;
            }
        }
    }
    if (middle_point == -1)
        return {};

    int p;
    vector<int> path;
    
    // from start to middle 
    p = middle_point;
    while (p != start) {
        p = forward_nodes_[p].parent;
        path.push_back(p);
    }
    std::ranges::reverse(path);

    // from middle to end
    p = middle_point;
    path.push_back(middle_point);
    while (p != end) {
        p = backward_nodes_[p].parent;
        path.push_back(p);
    }

    return path;
}


bool BiBFS::step(int side, std::queue<int> &queue, vector<Node> &nodes) {
    if (queue.empty())
        return false;

    int node_id = queue.front();
    if (closedset_[node_id])
        return false;
    
    closedset_[node_id] = 1;
    queue.pop();
    int d = nodes[node_id].distance + 1;

    for (const auto& [n, cost] : env->neighbors(node_id, neighbor_buffer_, side)) {
        Node &nb = nodes[n];
        if (nb.distance < 0) {
            nb.distance = d;
            nb.parent = node_id;
            queue.push(n);
            workset_.push_back(n);
        }
    }

    return true;
}


vector<int> BiBFS::find_path(int start, int end) {
    clear();

    std::queue<int> forward_queue, backward_queue;
    forward_queue.push(start);
    backward_queue.push(end);

    forward_nodes_[start].parent = start;
    forward_nodes_[start].distance = 0;
    backward_nodes_[end].parent = end;
    backward_nodes_[end].distance = 0;

    workset_.push_back(start);
    workset_.push_back(end);

    while (step(0, forward_queue, forward_nodes_) && step(1, backward_queue, backward_nodes_)) {
    }

    return reconstruct_path(start, end);
}
