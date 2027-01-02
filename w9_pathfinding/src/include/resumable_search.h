#pragma once

#include "env.h"


class ResumableSearch {
    public:
        Env* const env;
        ResumableSearch(Env* env, int start, bool reverse=false)
            : env(env), start_(start), reverse_(reverse) {}
        virtual ~ResumableSearch() = default;

        int start_node() {return start_;};
        virtual bool is_stale() const { return env_revision_ != env->revision(); }

        void set_start_node(int start) {
            if (start_ != start || is_stale()) {
                start_ = start;
                reset();
            }
        }

        void reset() {
            reset_search();
            env_revision_ = env->revision();
        }

        virtual double distance(int node_id) = 0;
        virtual Path find_path(int node_id) = 0;

    protected:
        int start_;
        bool reverse_;
        NeighborBuffer neighbor_buffer_;

    private:
        std::uint64_t env_revision_ = 0;
        virtual void reset_search() = 0;
};


class ResumableBFS : public ResumableSearch {
    struct Node {
        double distance;
        int parent;

        Node() : distance(-1), parent(-1) {};
    };

    public:
        ResumableBFS(Env* env, int start, bool reverse=false);
        double distance(int node_id) override;
        Path find_path(int node_id) override;

    private:
        vector<Node> nodes_;
        std::queue<int> openset_;
        void reset_search() override;
        void search(int node_id);
        Path reconstruct_path(int node_id);
};


class ResumableDijkstra : public ResumableSearch {
    typedef pair<double, int> key;
    typedef priority_queue<key, vector<key>, std::greater<key>> Queue;

    struct Node {
        double distance;
        int parent;
        bool closed;

        Node() : distance(-1), parent(-1), closed(false) {};
    };

    public:
        ResumableDijkstra(Env* env, int start, bool reverse=false);
        double distance(int node_id) override;
        Path find_path(int node_id) override;

    private:
        vector<Node> nodes_;
        Queue openset_;
        void search(int node_id);
        void reset_search() override;
        Path reconstruct_path(int node_id);
};


class ResumableAStar : public ResumableSearch {

    typedef pair<double, int> key;
    typedef priority_queue<key, vector<key>, std::greater<key>> Queue;

    struct Node {
        double distance;
        int parent;
        double f;
        bool closed;

        Node() : distance(-1), parent(-1), f(0), closed(false) {};
    };

    public:
        ResumableAStar(Env* env, int start, bool reverse=false);
        double distance(int node_id) override;
        Path find_path(int node_id) override;

    private:
        int end_ = -1;
        vector<Node> nodes_;
        Queue openset_;
        void search(int node_id);
        void reset_search() override;
        Path reconstruct_path(int node_id);
};
