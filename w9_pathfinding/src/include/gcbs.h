#pragma once

#include "cbs.h"


class GCBS : public CBS {
    // Greedy Conflict Based Search
    // Fast and complete but not optimal

    // Barer, M.; Sharon, G.; Stern, R.; and Felner, A. 2014.
    // Sub-optimal Variants of the Conflict-Based Search Algorithm for
    // the Multi-Agent Pathfinding Problem.

    public:
        using CBS::CBS;

    protected:
        SharedPath make_solution(Path&& path) override;
        double high_level_heuristics(CTNode &ct_node) override;
};
