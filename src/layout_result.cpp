#include "layout_result.h"

#include "layout_graph.h"
#include "layout_milp.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <ostream>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string>

namespace layout {
namespace {

bool nearly_equal(double a, double b) {
    return std::abs(a - b) <= 1e-10 * std::max({1.0, std::abs(a), std::abs(b)});
}

Point join_position(const Entity& first, const Entity& second) {
    for (Point a : {first.start, first.end}) {
        for (Point b : {second.start, second.end}) {
            if (nearly_equal(a.x, b.x) && nearly_equal(a.y, b.y)) return a;
        }
    }
    throw std::logic_error("selected inline junction has no shared belt endpoint");
}

const char* equipment_type(Kind kind) {
    switch (kind) {
        case Kind::UR5e: return "UR5e";
        case Kind::IRB4600: return "IRB4600";
        case Kind::Belt: return "belt";
        case Kind::Turn: return "turning_junction";
        case Kind::Switch: return "multiway_junction";
        default: throw std::logic_error("invalid equipment type in solution");
    }
}

// Flow conservation guarantees a source-to-sink path in this commodity's positive
// support, even if it splits across branches or contains circulation.
std::vector<int> equipment_route(const Graph& graph, const MilpSolution& solution,
                                 std::size_t box, double weight) {
    const auto& flow = solution.flows.at(box);
    if (flow.size() != graph.arcs.size()) throw std::runtime_error("invalid flow vector size");
    std::vector<std::vector<int>> outgoing(graph.node_count);
    for (std::size_t i = 0; i < flow.size(); ++i) {
        const auto& arc = graph.arcs[i];
        if (!std::isfinite(flow[i])) throw std::runtime_error("non-finite box flow");
        if (flow[i] > 1e-8 && solution.selected[i] > 0.5 && weight <= arc.capacity_kg) {
            outgoing[arc.from].push_back(static_cast<int>(i));
        }
    }
    const int source = graph.entities.front().out_node;
    const int sink = graph.entities.at(box + 1).in_node;
    std::vector<int> predecessor(graph.node_count, -1);
    std::queue<int> queue;
    queue.push(source);
    while (!queue.empty() && predecessor[sink] == -1) {
        const int node = queue.front();
        queue.pop();
        for (int id : outgoing[node]) {
            const int next = graph.arcs[id].to;
            if (next == source || predecessor[next] != -1) continue;
            predecessor[next] = id;
            queue.push(next);
        }
    }
    if (predecessor[sink] == -1) {
        throw std::runtime_error("no selected, load-compatible positive-flow path to output "
                                 + std::to_string(box));
    }
    std::vector<int> equipment;
    for (int node = sink; node != source; ) {
        const auto& arc = graph.arcs[predecessor[node]];
        if (arc.kind == ArcKind::Purchase) equipment.push_back(arc.from_entity);
        node = arc.from;
    }
    std::reverse(equipment.begin(), equipment.end());
    return equipment;
}

void write_point(std::ostream& out, Point p) {
    out << '[' << p.x << ", " << p.y << ']';
}

template<class T, class Write>
void write_array(std::ostream& out, const std::vector<T>& items, Write write_item) {
    out << '[';
    for (std::size_t i = 0; i < items.size(); ++i) {
        if (i) out << ", ";
        write_item(items[i]);
    }
    out << ']';
}

}  // namespace

void write_result_json(std::ostream& output, const Scenario& scenario, const Graph& graph,
                       const MilpSolution& solution) {
    if (solution.selected.size() != graph.arcs.size() || solution.flows.size() != scenario.outputs.size()) {
        throw std::runtime_error("solution dimensions differ from the scenario");
    }
    std::vector<int> equipment, joins, belts;
    std::vector<Point> small_arms;
    bool has_large_arm = false;
    double total = 0;
    for (std::size_t i = 0; i < graph.arcs.size(); ++i) {
        const double selected = solution.selected[i];
        if (!std::isfinite(selected) || std::min(std::abs(selected), std::abs(selected - 1)) > 1e-5) {
            throw std::runtime_error("non-binary equipment selection in solution");
        }
        if (selected <= 0.5) continue;
        const auto& arc = graph.arcs[i];
        total += arc.cost;
        if (arc.kind == ArcKind::Inline) joins.push_back(static_cast<int>(i));
        if (arc.kind == ArcKind::Purchase) {
            equipment.push_back(arc.from_entity);
            const auto& entity = graph.entities[arc.from_entity];
            if (entity.kind == Kind::UR5e) small_arms.push_back(entity.start);
            if (entity.kind == Kind::IRB4600) has_large_arm = true;
            if (entity.kind == Kind::Belt) belts.push_back(arc.from_entity);
        }
    }
    if (!std::isfinite(solution.cost) || std::abs(total - solution.cost) > 1e-5 * (1 + std::abs(total))) {
        throw std::runtime_error("selected equipment and junctions do not sum to the reported cost");
    }

    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    auto point = [&](Point p) { write_point(out, p); };
    out << "{\n  \"cases\": [{\n    \"cost\": " << solution.cost << ",\n    \"input\": ";
    point(graph.entities.front().start);
    out << ",\n    \"outputs\": ";
    write_array(out, scenario.outputs, point);
    out << ",\n    \"equipment\": ";
    write_array(out, equipment, [&](int id) {
        const auto& e = graph.entities[id];
        const auto& purchase = graph.arcs[e.purchase_arc];
        out << "{\"id\": " << id << ", \"type\": \"" << equipment_type(e.kind)
            << "\", \"cost\": " << purchase.cost;
        if (std::isfinite(purchase.capacity_kg)) out << ", \"capacity_kg\": " << purchase.capacity_kg;
        if (e.kind == Kind::Belt) {
            out << ", \"start\": ";
            point(e.start);
            out << ", \"end\": ";
            point(e.end);
        } else {
            out << ", \"position\": ";
            point(e.start);
        }
        out << '}';
    });
    out << ",\n    \"inline_junctions\": ";
    write_array(out, joins, [&](int id) {
        const auto& arc = graph.arcs[id];
        out << "{\"from\": " << arc.from_entity << ", \"to\": " << arc.to_entity
            << ", \"cost\": " << arc.cost << ", \"position\": ";
        point(join_position(graph.entities[arc.from_entity], graph.entities[arc.to_entity]));
        out << '}';
    });
    out << ",\n    \"routes\": [";
    for (std::size_t box = 0; box < scenario.outputs.size(); ++box) {
        if (box) out << ", ";
        out << "{\"output_index\": " << box;
        const double weight = scenario.weights.empty() ? 0 : scenario.weights.at(box);
        if (!scenario.weights.empty()) out << ", \"weight_kg\": " << weight;
        out << ", \"equipment_ids\": ";
        write_array(out, equipment_route(graph, solution, box, weight), [&](int id) { out << id; });
        out << '}';
    }
    out << ']';
    if (scenario.outputs.size() == 2 && !has_large_arm) {
        const Point a = scenario.outputs[0], b = scenario.outputs[1];
        if (a.x > 0 && a.y != 0 && nearly_equal(a.x, b.x) && nearly_equal(a.y, -b.y)) {
            out << ",\n    \"length\": " << a.x << ", \"width\": " << 2 * std::abs(a.y)
                << ",\n    \"arms\": ";
            write_array(out, small_arms, point);
            out << ",\n    \"belts\": ";
            write_array(out, belts, [&](int id) {
                out << '[';
                point(graph.entities[id].start);
                out << ", ";
                point(graph.entities[id].end);
                out << ']';
            });
        }
    }
    out << "\n  }]\n}\n";
    output << out.str();
    if (!output) throw std::runtime_error("could not write layout result");
}

}  // namespace layout
