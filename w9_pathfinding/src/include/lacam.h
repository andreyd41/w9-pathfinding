#pragma once

#include <deque>
#include <unordered_map>

#include "mapf.h"
#include "resumable_search.h"


class LaCAM : public AbsMAPF {
    /*
    Okumura, K. 2023. LaCAM: Search-Based Algorithm for
    Quick Multi-Agent Pathfinding. In Proceedings of AAAI
    Conference on Artificial Intelligence (AAAI).
    */

    // Maps agents to their required positions for the next timestep.
    using Constraints = std::unordered_map<int, int>;

    struct Node {
        vector<int> positions;
        vector<double> priorities;
        vector<int> agent_order;
        std::deque<Constraints> constraints{Constraints{}};

        Node(vector<int>&& agent_positions, vector<double>&& agent_priorities);
    };

    public:
        Env* env;
        LaCAM(Env* env);
        LaCAM(Env* env, int seed);

        void set_seed(int seed);
        vector<Path> mapf(vector<int> starts, vector<int> goals) override;
        vector<Path> mapf(vector<int> starts, vector<int> goals, int max_length, double max_time = 1.0);

    private:
        std::mt19937 rng_;
        vector<ResumableBFS> rrs_;
        NeighborBuffer neighbor_buffer_;

        vector<int> pibt(const Node& node, const Constraints& constraints);
        void add_next_constraints(Node& node, const Constraints& constraints);
};
