#include "layout_milp.h"
#include "layout_result.h"

#include <algorithm>
#include <cctype>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

int main() {
    using namespace layout;
    Scenario scenario;
    scenario.outputs = {{2, 0.5}, {2, -0.5}};
    scenario.weights = {16, 4};
    Graph graph;
    MilpSolution solution{0, {}, {{}, {}}};
    auto add_arc = [&](Arc arc, double heavy_flow, double light_flow) {
        graph.arcs.push_back(arc);
        solution.selected.push_back(1);
        solution.flows[0].push_back(heavy_flow);
        solution.flows[1].push_back(light_flow);
        solution.cost += arc.cost;
    };
    for (Point p : {Point{0, 0}, scenario.outputs[0], scenario.outputs[1]}) {
        int node = graph.node_count++;
        graph.entities.push_back({node == 0 ? Kind::Input : Kind::Output, p, p, node, node});
    }
    auto arm = [&](Kind kind, double cost, double capacity, double heavy, double light) {
        int id = static_cast<int>(graph.entities.size());
        int node = graph.node_count;
        graph.node_count += 2;
        graph.entities.push_back({kind, {}, {}, node, node + 1, static_cast<int>(graph.arcs.size())});
        add_arc({node, node + 1, id, id, ArcKind::Purchase, cost, capacity}, heavy, light);
        return id;
    };
    auto link = [&](int a, int b, double heavy, double light) {
        add_arc({graph.entities[a].out_node, graph.entities[b].in_node, a, b, ArcKind::Transfer},
                heavy, light);
    };
    int small = arm(Kind::UR5e, 1, 5, 0, 1);
    int left = arm(Kind::IRB4600, 3, 40, 0.75, 0);
    int right = arm(Kind::IRB4600, 3, 40, 0.75, 0);
    int last = arm(Kind::IRB4600, 3, 40, 1, 0);
    link(0, small, 0, 1);
    link(small, 2, 0, 1);
    link(small, 1, 0, 0);  // Geometrically shortest route to the heavy output.
    link(0, left, 0.5, 0);
    link(0, right, 0.5, 0);
    link(left, right, 0.25, 0);  // Circulation on top of fractional transport.
    link(right, left, 0.25, 0);
    link(left, last, 0.5, 0);
    link(right, last, 0.5, 0);
    link(last, 1, 1, 0);

    std::ostringstream out;
    write_result_json(out, scenario, graph, solution);
    std::string json = out.str();
    auto space = [](unsigned char c) { return std::isspace(c); };
    json.erase(std::remove_if(json.begin(), json.end(), space), json.end());
    auto route_has = [&](int box, const std::string& ids) {
        auto begin = json.find("\"output_index\":" + std::to_string(box));
        if (begin == std::string::npos) return false;
        return json.find("\"equipment_ids\":" + ids, begin) < json.find('}', begin);
    };
    if ((!route_has(0, "[4,6]") && !route_has(0, "[5,6]")) || !route_has(1, "[3]")) {
        std::cerr << "exported equipment IDs differ from the per-box flow paths\n";
        return 1;
    }
    // Moving the heavy flow to the 5 kg arm must invalidate the result.
    std::fill(solution.flows[0].begin(), solution.flows[0].end(), 0.0);
    for (std::size_t i = 0; i < graph.arcs.size(); ++i) {
        const Arc& a = graph.arcs[i];
        if ((a.from_entity == 0 || a.from_entity == small) && a.to_entity == small)
            solution.flows[0][i] = 1;
        if (a.from_entity == small && a.to_entity == 1) solution.flows[0][i] = 1;
    }
    std::ostringstream invalid;
    try {
        write_result_json(invalid, scenario, graph, solution);
    } catch (const std::runtime_error&) {
        return invalid.str().empty() ? 0 : 1;
    }
    std::cerr << "accepted an overloaded path\n";
    return 1;
}
