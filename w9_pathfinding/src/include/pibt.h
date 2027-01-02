#pragma once

#include <unordered_map>

#include "mapf.h"
#include "resumable_search.h"


class PIBT : public AbsMAPF {
    /*
    Priority Inheritance with Backtracking for Iterative
    Okumura et al. 2022. Priority Inheritance with Backtracking for Iterative 
    Multi-agent Path Finding. Artificial Intelligence (AIJ). 
    */

    public:
        Env* env;
        PIBT(Env* env);
        PIBT(Env* env, int seed);

        void set_seed(int seed);
        vector<Path> mapf(vector<int> starts, vector<int> goals) override;
        vector<Path> mapf(vector<int> starts, vector<int> goals, int max_length);

    private:
        struct Occupancy {
            int agent = -1;         // Agent at this vertex at time t, or -1 if empty.
            bool reserved = false;  // Whether this vertex is reserved for time t+1.
        };

        std::mt19937 rng_;
        
        size_t num_agents_;
        vector<int> pos_;
        vector<int> goals_;
        vector<int> next_pos_;
        vector<double> priority_;
        vector<Occupancy> occupancy_;
        vector<ResumableBFS> rrs_;
        NeighborBuffer neighbor_buffer_;

        void step();
        bool pibt(int i);
};
