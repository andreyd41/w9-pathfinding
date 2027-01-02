#pragma once

#include "pf.h"


class BiBFS : public AbsPathFinder {
    // Bidirectional Breadth-first search

    struct Node {
        int parent;
        int distance;  // from start to this node

        Node() : parent(-1), distance(-1) {};

        void clear() {
            parent = -1;
            distance = -1;
        }
    };

    public:
        Env* env;
        BiBFS(Env* env);

        vector<int> find_path(int start, int end) override;

    private:
        vector<Node> forward_nodes_, backward_nodes_;
        vector<int> workset_;
        NeighborBuffer neighbor_buffer_;
        vector<bool> closedset_;
        vector<int> reconstruct_path(int start, int end); 
        bool step(int side, std::queue<int> &queue, vector<Node> &nodes);
        void clear();
};
