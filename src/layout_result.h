#pragma once

#include <iosfwd>

namespace layout {

struct Scenario;
struct Graph;
struct MilpSolution;

// Write one solved scenario. Route equipment IDs refer to the same case's equipment list.
void write_result_json(std::ostream& output, const Scenario& scenario, const Graph& graph,
                       const MilpSolution& solution);

}  // namespace layout
