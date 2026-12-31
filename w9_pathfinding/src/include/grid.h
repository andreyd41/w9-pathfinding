#pragma once

#include "env.h"


class Grid : public GridEnv {

    public:

        struct Point {
            int x, y;

            Point() : x(0), y(0) {};
            Point(int x, int y) : x(x), y(y) {};

            friend Point operator + (const Point& a, const Point& b) {
                return {a.x + b.x, a.y + b.y};
            }
            bool operator == (const Point& p) const {
                return x == p.x && y == p.y;
            }
            std::string to_string() const {
                return "(" + std::to_string(x) + ", " + std::to_string(y) + ")";
            }
            friend std::ostream& operator << (std::ostream& os, const Point& p) {
                os << p.to_string();
                return os;
            }
        };

        Grid(int width, int height);
        Grid(int width, int height, vector<double> weights);
        Grid(vector<vector<double>> &weights);
        Grid(const Grid&) = default;

        std::unique_ptr<Env> clone() const override {
            return std::make_unique<Grid>(*this);
        }
        const int width, height;

        bool get_passable_left_right_border() const {
            return passable_left_right_border;
        }

        void set_passable_left_right_border(bool enabled) {
            set_option(passable_left_right_border, enabled);
        }

        bool get_passable_up_down_border() const {
            return passable_up_down_border;
        }

        void set_passable_up_down_border(bool enabled) {
            set_option(passable_up_down_border, enabled);
        }

        double get_diagonal_movement_cost_multiplier() const {
            return diagonal_movement_cost_multiplier;
        }

        void set_diagonal_movement_cost_multiplier(double multiplier) {
            set_option(diagonal_movement_cost_multiplier, multiplier);
        }

        size_t size() const override;
        void set_diagonal_movement(int);
        int get_diagonal_movement() const;
        void show_obstacle_map() const;
        bool is_inside(const Point &p) const;
        vector<pair<int, double>> get_neighbors(int node, bool reversed=false, bool include_self=false) const override;
        int get_node_id(const Point &p) const;
        Point get_coordinates(int node) const;
        double estimate_distance(int v1, int v2) const override;
        std::string node_to_string(int v) const override;
        double calculate_cost(const Path& path) override;

    private:
        bool passable_left_right_border = false, passable_up_down_border = false;
        double diagonal_movement_cost_multiplier = 1;

        // 0 - without diagonal movements
        // 1 - allow only when no obstacle
        // 2 - allow if at most one obstacle
        // 3 - always allow
        int diagonal_movement_ = 0;

        static const std::array<Point, 8> directions_;

        void warp_point(Point &p) const;
};
