#pragma once

#include "layout_graph.h"

#include <cstddef>
#include <iosfwd>
#include <vector>

namespace layout {

struct MilpSolution {
    double cost;
    std::vector<double> selected;            // One binary decision per augmented arc.
    std::vector<std::vector<double>> flows;  // flows[output][arc], including purchase arcs.
};

struct ModelStats {
    std::size_t binary, continuous, rows, nonzeros;
};

ModelStats model_stats(const Graph& graph, const std::vector<double>& weights);

// A result is returned only when the solver reports optimality.
MilpSolution solve_milp(const Graph& graph, const std::vector<double>& weights);

// LP variables x<arc> and f<output>_<arc> use the same zero-based indices as the solution.
void write_lp(const Graph& graph, const std::vector<double>& weights, std::ostream& output);

}  // namespace layout
