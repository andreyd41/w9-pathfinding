#pragma once

#include "mapf.h"
#include "resumable_search.h"
#include "reservation_table.h"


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
        vector<Path> mapf(vector<int> starts, vector<int> goals);
        vector<Path> mapf(
            vector<int> starts,
            vector<int> goals,
            int max_length,
            const ReservationTable *rt
        );

    private:
        std::mt19937 rng_;
        
        size_t num_agents_;
        vector<int> pos_;
        vector<int> goals_;
        vector<int> next_pos_;
        vector<double> epsilon_; 
        vector<double> priority_;
        std::unordered_map<int, int> occupied_;

        void step(int time, const ReservationTable *rt, vector<ResumableBFS>& rrs);
        bool pibt(int i, int time, const ReservationTable *rt, vector<ResumableBFS>& rrs);
};
