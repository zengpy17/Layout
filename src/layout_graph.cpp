#include "layout_graph.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace layout {
namespace {

constexpr int missing = -1;
constexpr int max_index = std::numeric_limits<int>::max();
constexpr double unrestricted = std::numeric_limits<double>::infinity();
constexpr double base_clearance = 0.3;
constexpr double belt_clearance = 0.1;

struct Step { int x, y; };
constexpr std::array<Step, 4> directions{{{1, 0}, {1, 1}, {0, 1}, {-1, 1}}};

double distance(Point a, Point b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

double distance_to_segment(Point p, Point start, Point end) {
    const double length = distance(start, end);
    const double ux = (end.x - start.x) / length;
    const double uy = (end.y - start.y) / length;
    const double dx = p.x - start.x, dy = p.y - start.y;
    const double along = std::clamp(dx * ux + dy * uy, 0.0, length);
    return std::hypot(dx - along * ux, dy - along * uy);
}

bool finite_nonnegative(double value) {
    return std::isfinite(value) && value >= 0;
}

void validate(const Scenario& s) {
    if (s.outputs.empty() || (!s.weights.empty() && s.weights.size() != s.outputs.size()))
        throw std::invalid_argument("provide at least one output and, for payload cases, one weight per output");
    if (!std::isfinite(s.spacing) || s.spacing <= 0)
        throw std::invalid_argument("grid spacing must be finite and positive");
    for (Point p : s.outputs)
        if (!std::isfinite(p.x) || !std::isfinite(p.y))
            throw std::invalid_argument("output coordinates must be finite");
    for (double weight : s.weights)
        if (!finite_nonnegative(weight))
            throw std::invalid_argument("weights must be finite and nonnegative");
    const auto& c = s.costs;
    for (double cost : {c.ur5e, c.irb4600, c.belt_per_meter, c.motor, c.turn, c.switch_junction})
        if (!finite_nonnegative(cost))
            throw std::invalid_argument("equipment costs must be finite and nonnegative");
}

struct Cell {
    int ur = missing, irb = missing, turn = missing, junction = missing;
    std::array<int, 4> belts{{missing, missing, missing, missing}};
};

// Index lattice points by integers, including when the spacing is a decimal value.
int floor_index(double coordinate, double spacing) {
    const double q = coordinate / spacing;
    if (!std::isfinite(q) || std::abs(q) > max_index - 4)
        throw std::length_error("grid coordinates exceed the integer index range");
    const double nearest = std::round(q);
    const double tolerance = 4 * std::numeric_limits<double>::epsilon() * std::max(1.0, std::abs(q));
    return static_cast<int>(std::abs(q - nearest) <= tolerance ? nearest : std::floor(q));
}

struct Grid {
    double spacing;
    int left = 0, bottom = 0, nx, ny;
    std::vector<Cell> cells;

    explicit Grid(const Scenario& s) : spacing(s.spacing) {
        int right = 0, top = 0;
        for (Point p : s.outputs) {
            const int x = floor_index(p.x, spacing), y = floor_index(p.y, spacing);
            left = std::min(left, x);
            right = std::max(right, x);
            bottom = std::min(bottom, y);
            top = std::max(top, y);
        }
        // The study searches a rectangle padded by one grid interval on every side.
        const long long columns = static_cast<long long>(right) - left + 3;
        const long long rows = static_cast<long long>(top) - bottom + 3;
        if (columns > max_index / rows)
            throw std::length_error("grid has too many sites for the graph index type");
        --left;
        --bottom;
        nx = static_cast<int>(columns);
        ny = static_cast<int>(rows);
        const Point low = position(-1, -1), high = position(nx, ny);
        if (!std::isfinite(low.x) || !std::isfinite(low.y) ||
            !std::isfinite(high.x) || !std::isfinite(high.y) ||
            !std::isfinite(std::hypot(spacing, spacing)))
            throw std::length_error("grid geometry exceeds floating-point range");
        cells.resize(static_cast<std::size_t>(nx) * ny);
    }

    Point position(int x, int y) const { return {(left + x) * spacing, (bottom + y) * spacing}; }
    int site(int x, int y) const { return x * ny + y; }
    bool contains(int x, int y) const { return x >= 0 && x < nx && y >= 0 && y < ny; }
};

class Builder {
public:
    explicit Builder(const Scenario& s) : scenario(s), grid(s), ports{{0, 0}} {
        ports.insert(ports.end(), s.outputs.begin(), s.outputs.end());
    }

    Graph build() {
        for (Point port : ports) {
            const Kind kind = graph.entities.empty() ? Kind::Input : Kind::Output;
            add_entity(kind, port, port, 0, unrestricted, missing);
        }
        for (int x = 0; x < grid.nx; ++x)
            for (int y = 0; y < grid.ny; ++y)
                place_equipment(x, y);
        for (int x = 0; x < grid.nx; ++x) {
            for (int y = 0; y < grid.ny; ++y) {
                const Cell& cell = grid.cells[grid.site(x, y)];
                for (int arm : {cell.ur, cell.irb})
                    if (arm != missing)
                        connect_arm(arm, x, y);
                connect_belts(cell, x, y);
            }
        }
        return std::move(graph);
    }

private:
    const Scenario& scenario;
    Grid grid;
    std::vector<Point> ports;
    Graph graph;

    int add_arc(Arc arc) {
        if (graph.arcs.size() >= static_cast<std::size_t>(max_index))
            throw std::length_error("too many arcs for the graph index type");
        graph.arcs.push_back(arc);
        return static_cast<int>(graph.arcs.size()) - 1;
    }

    int add_entity(Kind kind, Point a, Point b, double cost, double capacity, int site) {
        const bool port = kind == Kind::Input || kind == Kind::Output;
        if (graph.node_count > max_index - (port ? 1 : 2))
            throw std::length_error("too many nodes for the graph index type");
        const int id = static_cast<int>(graph.entities.size());
        const int in = graph.node_count++;
        const int out = port ? in : graph.node_count++;
        int purchase = missing;
        if (!port)
            purchase = add_arc({in, out, id, id, ArcKind::Purchase, cost, capacity, site});
        graph.entities.push_back({kind, a, b, in, out, purchase});
        return id;
    }

    void place_equipment(int x, int y) {
        const auto& costs = scenario.costs;
        const int site = grid.site(x, y);
        Cell& cell = grid.cells[site];
        const Point base = grid.position(x, y);
        if (std::none_of(ports.begin(), ports.end(), [&](Point p) { return distance(base, p) < base_clearance; })) {
            cell.ur = add_entity(Kind::UR5e, base, base, costs.ur5e, 5.0, site);
            if (!scenario.weights.empty())
                cell.irb = add_entity(Kind::IRB4600, base, base, costs.irb4600, 40.0, site);
            cell.turn = add_entity(Kind::Turn, base, base, costs.turn, 10000., site);
            cell.junction = add_entity(Kind::Switch, base, base, costs.switch_junction, 10000., site);
        }
        for (std::size_t d = 0; d < directions.size(); ++d) {
            const Point end = grid.position(x + directions[d].x, y + directions[d].y);
            const bool blocks_port = std::any_of(ports.begin(), ports.end(), [&](Point p) {
                return distance_to_segment(p, base, end) < belt_clearance;
            });
            if (!blocks_port) {
                const double cost = costs.motor + costs.belt_per_meter * distance(base, end);
                if (!std::isfinite(cost)) throw std::overflow_error("belt cost exceeds floating-point range");
                cell.belts[d] = add_entity(Kind::Belt, base, end, cost, 10000., missing);
            }
        }
    }

    int link(int a, int b, ArcKind kind = ArcKind::Transfer, double cost = 0.0, int site = missing) {
        return add_arc({graph.entities[a].out_node, graph.entities[b].in_node, a, b, kind,
                        cost, unrestricted, site});
    }

    void link_pair(int a, int b, ArcKind kind = ArcKind::Transfer, double cost = 0.0, int site = missing) {
        const int forward = link(a, b, kind, cost, site);
        const int backward = link(b, a, kind, cost, site);
        graph.arcs[forward].reverse = backward;
        graph.arcs[backward].reverse = forward;
    }

    void connect_arm(int arm, int x, int y) {
        const Entity& entity = graph.entities[arm];
        const Point base = entity.start;
        const bool heavy = entity.kind == Kind::IRB4600;
        const double pick = heavy ? 2.3 : 0.8;
        for (int p = 0; p < static_cast<int>(ports.size()); ++p) {
            // The UR5e-only experiment uses an axis-aligned pickup window; the
            // payload experiment uses a circular reach for each manipulator type.
            const double reach = scenario.weights.empty()
                ? std::max(std::abs(base.x - ports[p].x), std::abs(base.y - ports[p].y))
                : distance(base, ports[p]);
            if (reach <= pick) {
                if (p == 0) link(p, arm);
                else link(arm, p);
            }
        }
        const double handover = heavy ? 5.7 : 2.1;
        const double belt_reach = pick - belt_clearance;
        const double range = std::max(handover, belt_reach + grid.spacing);
        const int radius = static_cast<int>(std::min<double>(std::max(grid.nx, grid.ny), std::ceil(range / grid.spacing)));
        const int x_end = x + std::min(radius, grid.nx - 1 - x);
        const int y_end = y + std::min(radius, grid.ny - 1 - y);
        for (int xx = std::max(0, x - radius); xx <= x_end; ++xx) {
            for (int yy = std::max(0, y - radius); yy <= y_end; ++yy) {
                const Cell& other = grid.cells[grid.site(xx, yy)];
                const double separation = distance(base, grid.position(xx, yy));
                if (separation >= base_clearance) {
                    const int peer = heavy ? other.irb : other.ur;
                    if (peer > arm && separation <= handover) link_pair(arm, peer);
                    // Mixed-arm handoffs in the payload experiment run from IRB4600 to UR5e.
                    if (heavy && other.ur != missing && separation <= 3.8) link(arm, other.ur);
                }
                for (int belt : other.belts) {
                    if (belt == missing) continue;
                    const Entity& segment = graph.entities[belt];
                    const double gap = distance_to_segment(base, segment.start, segment.end);
                    if (gap >= base_clearance && gap <= belt_reach) link_pair(arm, belt);
                }
            }
        }
    }

    void connect_belts(const Cell& cell, int x, int y) {
        for (std::size_t d = 0; d < directions.size(); ++d) {
            const int belt = cell.belts[d];
            if (belt == missing) continue;
            for (int junction : {cell.turn, cell.junction})
                if (junction != missing) link_pair(belt, junction);
            const int next_x = x + directions[d].x, next_y = y + directions[d].y;
            if (!grid.contains(next_x, next_y)) continue;
            const int site = grid.site(next_x, next_y);
            const Cell& next = grid.cells[site];
            for (int junction : {next.turn, next.junction})
                if (junction != missing) link_pair(belt, junction);
            if (next.belts[d] != missing)
                link_pair(belt, next.belts[d], ArcKind::Inline, -scenario.costs.motor, site);
        }
    }
};

}  // namespace

Graph build_graph(const Scenario& scenario) {
    validate(scenario);
    return Builder(scenario).build();
}

}  // namespace layout
