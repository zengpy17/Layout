#include "layout_milp.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <iomanip>
#include <map>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>

#ifdef LAYOUT_USE_GUROBI
#include <gurobi_c.h>
#elif defined(LAYOUT_USE_HIGHS)
#include <interfaces/highs_c_api.h>
#endif

namespace layout {
namespace {

int checked_size(std::size_t size) {
    if (size > static_cast<std::size_t>(INT_MAX))
        throw std::length_error("Model exceeds the supported solver index range");
    return static_cast<int>(size);
}

#ifdef LAYOUT_USE_HIGHS
using MatrixIndex = HighsInt;
#else
using MatrixIndex = int;
#endif

// A row-oriented sparse matrix shared by the native solvers and the LP writer.
struct Model {
    int arcs, boxes;
    std::vector<double> cost, lower;
    std::vector<MatrixIndex> starts{0}, columns;
    std::vector<double> coefficients, rhs;
    std::vector<char> sense;

    int flow(int box, int arc) const { return (1 + box) * arcs + arc; }
    void term(int column, double coefficient = 1.0) {
        columns.push_back(column);
        coefficients.push_back(coefficient);
    }
    void end_row(char relation, double bound) {
        starts.push_back(checked_size(columns.size()));
        sense.push_back(relation);
        rhs.push_back(bound);
    }
    void pair_row(int a, int b, double b_coeff, char relation, double bound) {
        term(a);
        term(b, b_coeff);
        end_row(relation, bound);
    }
};

Model formulate(const Graph& graph, const std::vector<double>& weights) {
    const auto num_outputs = std::count_if(graph.entities.begin(), graph.entities.end(),
        [](const Entity& entity) { return entity.kind == Kind::Output; });
    const int boxes = checked_size(num_outputs);
    const int arcs = checked_size(graph.arcs.size());
    if (!boxes || !arcs)
        throw std::invalid_argument("A layout model needs outputs and candidate arcs");
    if (!weights.empty() && weights.size() != static_cast<std::size_t>(boxes))
        throw std::invalid_argument("Provide one box weight for each output");
    for (double weight : weights)
        if (!std::isfinite(weight) || weight < 0)
            throw std::invalid_argument("Box weights must be finite and nonnegative");
    if (static_cast<long long>(arcs) * (1LL + boxes) > INT_MAX)
        throw std::length_error("Too many flow variables for the solver");
    Model model;
    model.arcs = arcs;
    model.boxes = boxes;
    const auto variables = static_cast<std::size_t>(arcs) * (1 + boxes);
    model.cost.assign(variables, 0.0);
    model.lower.assign(variables, 0.0);
    model.columns.reserve(static_cast<std::size_t>(arcs) * boxes * 4);
    model.coefficients.reserve(model.columns.capacity());
    std::vector<std::vector<int>> incident(graph.node_count);
    std::vector<std::vector<int>> inline_in(graph.entities.size()), inline_out(graph.entities.size());
    std::vector<std::vector<int>> turn_ports(graph.entities.size());
    std::map<int, std::vector<int>> occupants;

    for (int a = 0; a < arcs; ++a) {
        const auto& arc = graph.arcs[a];
        const auto& from = graph.entities[arc.from_entity];
        const auto& to = graph.entities[arc.to_entity];
        model.cost[a] = arc.cost;
        incident[arc.from].push_back(-(a + 1));
        incident[arc.to].push_back(a + 1);
        if (arc.site >= 0)
            occupants[arc.site].push_back(a);
        if (arc.kind == ArcKind::Inline) {
            inline_out[arc.from_entity].push_back(a);
            inline_in[arc.to_entity].push_back(a);
        }
        if (arc.kind == ArcKind::Transfer) {
            if (to.kind == Kind::Turn)
                turn_ports[arc.to_entity].push_back(a);
            if (from.kind != Kind::Turn && to.kind != Kind::Turn)
                model.lower[a] = 1;  // A free handover is always available between purchased devices.
        }
        for (int box = 0; box < boxes; ++box) {
            const int flow = model.flow(box, a);
            if (!weights.empty() && weights[box] > arc.capacity_kg) {
                model.term(flow);
                model.end_row('=', 0);
            }
            model.pair_row(flow, a, -1, '<', 0);
        }
    }

    // One unit leaves the input and arrives at the designated output for each box.
    for (int n = 0; n < graph.node_count; ++n) {
        for (int box = 0; box < boxes; ++box) {
            for (int entry : incident[n])
                model.term(model.flow(box, std::abs(entry) - 1), entry > 0 ? 1.0 : -1.0);
            const int demand = (n == graph.entities[1 + box].in_node) -
                               (n == graph.entities[0].out_node);
            model.end_row('=', demand);
        }
    }
    for (const auto& site : occupants) {
        for (int a : site.second)
            model.term(a);
        model.end_row('<', 1);
    }

    // An inline join shares one motor. It can only join purchased belt segments.
    // Each directed join excludes other incoming/outgoing inline joins on its ends;
    // retaining the per-arc inequalities also preserves the published model counts.
    for (int a = 0; a < arcs; ++a) {
        const auto& arc = graph.arcs[a];
        if (arc.kind != ArcKind::Inline)
            continue;
        model.pair_row(a, graph.entities[arc.from_entity].purchase_arc, -1, '<', 0);
        model.pair_row(a, graph.entities[arc.to_entity].purchase_arc, -1, '<', 0);
        for (int other : inline_out[arc.from_entity])
            if (other != a)
                model.pair_row(a, other, 1, '<', 1);
        for (int other : inline_in[arc.to_entity])
            if (other != a)
                model.pair_row(a, other, 1, '<', 1);
    }
    // A turning junction has at most two connected ports. Each port is bidirectional.
    for (std::size_t i = 0; i < graph.entities.size(); ++i) {
        if (graph.entities[i].kind != Kind::Turn)
            continue;
        for (int a : turn_ports[i]) {
            const int reverse = graph.arcs[a].reverse;
            if (reverse < 0)
                throw std::logic_error("A turning junction port is missing its reverse transfer");
            model.pair_row(a, reverse, -1, '=', 0);
        }
        for (int a : turn_ports[i])
            model.term(a);
        model.end_row('<', 2);
    }
    checked_size(model.rhs.size());
    return model;
}

std::string variable_name(const Model& model, int col) {
    if (col < model.arcs)
        return "x" + std::to_string(col);
    return "f" + std::to_string(col / model.arcs - 1) + "_" + std::to_string(col % model.arcs);
}

void lp_term(std::ostream& out, double value, const std::string& variable, int count) {
    if (count && count % 8 == 0)
        out << "\n  ";
    out << (value < 0 ? " - " : " + ");
    if (std::abs(value) != 1.0)
        out << std::abs(value) << ' ';
    out << variable;
}

#if defined(LAYOUT_USE_GUROBI) || defined(LAYOUT_USE_HIGHS)
MilpSolution unpack(std::size_t arcs, double cost, const std::vector<double>& primal) {
    MilpSolution result;
    result.cost = cost;
    result.selected.assign(primal.begin(), primal.begin() + arcs);
    for (std::size_t i = arcs; i < primal.size(); i += arcs) {
        auto begin = primal.begin() + i;
        result.flows.emplace_back(begin, begin + arcs);
    }
    return result;
}
#endif

}  // namespace

ModelStats model_stats(const Graph& graph, const std::vector<double>& weights) {
    const auto model = formulate(graph, weights);
    return {graph.arcs.size(), model.cost.size() - graph.arcs.size(),
            model.rhs.size(), model.columns.size()};
}

void write_lp(const Graph& graph, const std::vector<double>& weights, std::ostream& out) {
    const auto model = formulate(graph, weights);
    out << std::setprecision(17) << "Minimize\n budget:";
    int terms = 0;
    for (int a = 0; a < model.arcs; ++a)
        if (model.cost[a] != 0)
            lp_term(out, model.cost[a], variable_name(model, a), terms++);
    if (!terms)
        out << " 0 x0";
    out << "\nSubject To\n";
    for (std::size_t r = 0; r < model.rhs.size(); ++r) {
        out << " r" << r << ":";
        const int start = model.starts[r];
        const int end = model.starts[r + 1];
        if (start == end)
            out << " 0 x0";
        for (int i = start; i < end; ++i)
            lp_term(out, model.coefficients[i], variable_name(model, model.columns[i]), i - start);
        out << (model.sense[r] == '=' ? " = " : " <= ") << model.rhs[r] << '\n';
    }
    out << "Bounds\n";
    for (int a = 0; a < model.arcs; ++a)
        if (model.lower[a] == 1)
            out << " x" << a << " = 1\n";
    // Continuous flows have the LP default lower bound of zero; f <= x <= 1.
    out << "Binary\n";
    for (int a = 0; a < model.arcs; ++a)
        out << " x" << a << '\n';
    out << "End\n";
    if (!out)
        throw std::runtime_error("Could not write LP model");
}

MilpSolution solve_milp(const Graph& graph, const std::vector<double>& weights) {
#ifdef LAYOUT_USE_GUROBI
    GRBenv* raw_env = nullptr;
    const int init = GRBemptyenv(&raw_env);
    std::unique_ptr<GRBenv, decltype(&GRBfreeenv)> env(raw_env, &GRBfreeenv);
    auto check = [&](int code) {
        if (code != 0)
            throw std::runtime_error("Gurobi error " + std::to_string(code) + ": " +
                                     (env ? GRBgeterrormsg(env.get()) : "could not initialize"));
    };
    check(init);
    check(GRBsetintparam(env.get(), GRB_INT_PAR_OUTPUTFLAG, 0));
    check(GRBsetdblparam(env.get(), GRB_DBL_PAR_MIPGAP, 0));
    check(GRBsetdblparam(env.get(), GRB_DBL_PAR_MIPGAPABS, 0));
    check(GRBstartenv(env.get()));

    std::unique_ptr<GRBmodel, decltype(&GRBfreemodel)> problem(nullptr, &GRBfreemodel);
    int variables;
    {
        auto model = formulate(graph, weights);
        variables = checked_size(model.cost.size());
        std::vector<char> types(variables, GRB_CONTINUOUS);
        std::fill_n(types.begin(), model.arcs, GRB_BINARY);
        std::vector<double> upper(variables, 1.0);
        GRBmodel* raw_problem = nullptr;
        const int init_model = GRBnewmodel(env.get(), &raw_problem, "layout", variables,
            model.cost.data(), model.lower.data(), upper.data(), types.data(), nullptr);
        problem.reset(raw_problem);
        check(init_model);
        check(GRBaddconstrs(problem.get(), checked_size(model.rhs.size()), checked_size(model.columns.size()),
                            model.starts.data(), model.columns.data(), model.coefficients.data(),
                            model.sense.data(), model.rhs.data(), nullptr));
    }
    check(GRBoptimize(problem.get()));
    int status = 0;
    check(GRBgetintattr(problem.get(), GRB_INT_ATTR_STATUS, &status));
    if (status == GRB_INFEASIBLE || status == GRB_INF_OR_UNBD)
        throw std::runtime_error("Layout MILP is infeasible");
    if (status != GRB_OPTIMAL)
        throw std::runtime_error("Gurobi stopped before proving optimality (status " +
                                 std::to_string(status) + ")");
    double cost = 0.0;
    check(GRBgetdblattr(problem.get(), GRB_DBL_ATTR_OBJVAL, &cost));
    std::vector<double> primal(variables);
    check(GRBgetdblattrarray(problem.get(), GRB_DBL_ATTR_X, 0, variables, primal.data()));
    return unpack(graph.arcs.size(), cost, primal);
#elif defined(LAYOUT_USE_HIGHS)
    std::unique_ptr<void, decltype(&Highs_destroy)> solver(Highs_create(), &Highs_destroy);
    if (!solver)
        throw std::runtime_error("Could not initialize HiGHS");
    auto check = [](HighsInt status, const char* operation) {
        if (status == kHighsStatusError)
            throw std::runtime_error(std::string("HiGHS failed while ") + operation);
    };
    check(Highs_setBoolOptionValue(solver.get(), "output_flag", 0), "setting output options");
    check(Highs_setDoubleOptionValue(solver.get(), "mip_rel_gap", 0), "setting the relative gap");
    check(Highs_setDoubleOptionValue(solver.get(), "mip_abs_gap", 0), "setting the absolute gap");
    int variables;
    {
        const auto model = formulate(graph, weights);
        variables = checked_size(model.cost.size());
        std::vector<HighsInt> types(variables, kHighsVarTypeContinuous);
        std::fill_n(types.begin(), model.arcs, kHighsVarTypeInteger);
        std::vector<double> upper(variables, 1.0);
        std::vector<double> row_lower = model.rhs;
        const double infinity = Highs_getInfinity(solver.get());
        for (std::size_t r = 0; r < model.sense.size(); ++r)
            if (model.sense[r] == '<')
                row_lower[r] = -infinity;
        check(Highs_passMip(solver.get(), variables, checked_size(row_lower.size()),
                            checked_size(model.columns.size()), kHighsMatrixFormatRowwise, kHighsObjSenseMinimize,
                            0.0, model.cost.data(), model.lower.data(), upper.data(), row_lower.data(),
                            model.rhs.data(), model.starts.data(), model.columns.data(), model.coefficients.data(),
                            types.data()), "loading the MILP");
    }
    check(Highs_run(solver.get()), "solving the MILP");
    const auto status = Highs_getModelStatus(solver.get());
    if (status == kHighsModelStatusInfeasible || status == kHighsModelStatusUnboundedOrInfeasible)
        throw std::runtime_error("Layout MILP is infeasible");
    if (status != kHighsModelStatusOptimal)
        throw std::runtime_error("HiGHS stopped before proving optimality (status " +
                                 std::to_string(status) + ")");
    std::vector<double> primal(variables);
    check(Highs_getSolution(solver.get(), primal.data(), nullptr, nullptr, nullptr),
          "reading primal values");
    return unpack(graph.arcs.size(), Highs_getObjectiveValue(solver.get()), primal);
#else
    (void)graph;
    (void)weights;
    throw std::runtime_error("This build supports LP export only; configure a HiGHS or Gurobi backend to solve");
#endif
}

}  // namespace layout
