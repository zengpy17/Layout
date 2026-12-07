#pragma once

#include <limits>
#include <vector>

namespace layout {

struct Point {
    double x, y;
};

struct Costs {
    double ur5e = 1.0;
    double irb4600 = 3.0;
    double belt_per_meter = 0.2;
    double motor = 0.1;
    double turn = 0.05;
    double switch_junction = 0.1;
};

struct Scenario {
    std::vector<Point> outputs;
    // A weight per output enables the heterogeneous-arm payload experiment.
    std::vector<double> weights;
    double spacing = 0.5;
    Costs costs;
};

enum class Kind { Input, Output, UR5e, IRB4600, Belt, Turn, Switch };
enum class ArcKind { Purchase, Transfer, Inline };

struct Entity {
    Kind kind;
    Point start, end;  // The endpoints coincide for point equipment and ports.
    int in_node, out_node;
    int purchase_arc = -1;
};

struct Arc {
    int from, to;                // Nodes of the augmented flow graph.
    int from_entity, to_entity;  // Coincide on a purchase arc.
    ArcKind kind;
    double cost = 0.0;
    double capacity_kg = std::numeric_limits<double>::infinity();
    int site = -1;     // Purchases and inline joins occupying the same grid site conflict.
    int reverse = -1;  // Opposite directed transfer between the same entities, if present.
};

struct Graph {
    // Entity 0 is the input. The next entities are the outputs in scenario order.
    std::vector<Entity> entities;
    std::vector<Arc> arcs;
    int node_count = 0;
};

Graph build_graph(const Scenario& scenario);

}  // namespace layout
