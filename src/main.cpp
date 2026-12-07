#include "layout_graph.h"
#include "layout_milp.h"
#include "layout_result.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

namespace fs = std::filesystem;
namespace {

const char* usage = R"(Usage: layout-opt SCENE [options]

  --figure11 LENGTH WIDTH  Two symmetric outputs at (L, +/-W/2), in metres
  --target X Y            Add one output; repeat for the UR5e + conveyor model
  --box X Y KG            Add one output and weight; repeat for the payload model

  --spacing METRES        Grid spacing (default 0.5)
  --cost NAME PRICE       Override ur5e, irb4600, belt_per_meter, motor, turn, or switch
  -o, --output FILE       Write the optimal layout and routes as JSON (default: stdout)
  --lp FILE               Export the MILP in LP format without solving
  --stats                 Print the model size without solving
)";

struct Options {
    layout::Scenario scenario;
    fs::path output, lp;
    bool stats = false;
};

Options parse(int argc, char* argv[]) {
    Options options;
    auto& scenario = options.scenario;
    std::string scene_type;
    const std::map<std::string, double layout::Costs::*> prices{
        {"ur5e", &layout::Costs::ur5e}, {"irb4600", &layout::Costs::irb4600},
        {"belt_per_meter", &layout::Costs::belt_per_meter}, {"motor", &layout::Costs::motor},
        {"turn", &layout::Costs::turn}, {"switch", &layout::Costs::switch_junction}
    };
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string {
            if (++i >= argc) throw std::invalid_argument("missing argument for " + arg);
            return argv[i];
        };
        auto number = [&]() {
            const std::string value = next();
            std::size_t used = 0;
            double n;
            try { n = std::stod(value, &used); }
            catch (const std::exception&) { throw std::invalid_argument("invalid number for " + arg + ": " + value); }
            if (used != value.size() || !std::isfinite(n))
                throw std::invalid_argument("invalid number for " + arg + ": " + value);
            return n;
        };
        if (arg == "--figure11" || arg == "--target" || arg == "--box") {
            if (!scene_type.empty() && (scene_type != arg || arg == "--figure11"))
                throw std::invalid_argument("choose one scene type: --figure11, --target, or --box");
            scene_type = arg;
            const double x = number();
            const double y = number();
            if (arg == "--figure11") {
                if (x <= 0 || y <= 0) throw std::invalid_argument("length and width must be positive");
                scenario.outputs = {{x, y / 2}, {x, -y / 2}};
            } else {
                scenario.outputs.push_back({x, y});
                if (arg == "--box") scenario.weights.push_back(number());
            }
        } else if (arg == "--spacing") {
            scenario.spacing = number();
        } else if (arg == "--cost") {
            const auto name = next();
            const auto price = prices.find(name);
            if (price == prices.end()) throw std::invalid_argument("unknown cost: " + name);
            scenario.costs.*(price->second) = number();
        } else if (arg == "--lp") {
            options.lp = next();
        } else if (arg == "--stats") {
            options.stats = true;
        } else if (arg == "--output" || arg == "-o") {
            options.output = next();
        } else {
            throw std::invalid_argument("unknown option: " + arg);
        }
    }
    if (scenario.outputs.empty()) throw std::invalid_argument("specify a scene (see --help)");
    if (int(options.stats) + int(!options.output.empty()) + int(!options.lp.empty()) > 1)
        throw std::invalid_argument("choose one output mode: --output, --lp, or --stats");
    return options;
}

// Write beside the destination, so a failed solve or interrupted write preserves the old file.
template <class Writer>
void write_file(const fs::path& destination, Writer writer) {
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    fs::path scratch;
    unsigned int attempt = 0;
    do {
        scratch = destination.parent_path() /
                  (".layout-tmp-" + std::to_string(stamp) + "-" + std::to_string(attempt++));
    } while (!fs::create_directory(scratch));
    const fs::path pending = scratch / "output";
    try {
        std::ofstream stream;
        stream.exceptions(std::ios::badbit | std::ios::failbit);
        stream.open(pending);
        writer(stream);
        stream.close();
        fs::rename(pending, destination);
    } catch (...) {
        std::error_code ec;
        fs::remove(pending, ec);
        fs::remove(scratch, ec);
        throw;
    }
    fs::remove(scratch);
}
}  // namespace

int main(int argc, char* argv[]) {
    if (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h")) {
        std::cout << usage;
        return 0;
    }
    try {
        const Options options = parse(argc, argv);
        const auto& s = options.scenario;
        const auto graph = layout::build_graph(s);
        if (options.stats) {
            const auto stats = layout::model_stats(graph, s.weights);
            std::cout << graph.node_count << " nodes, " << stats.binary << " binary, "
                      << stats.continuous << " continuous, " << stats.rows << " constraints, "
                      << stats.nonzeros << " nonzeros\n";
        } else if (!options.lp.empty()) {
            write_file(options.lp, [&](std::ostream& out) { layout::write_lp(graph, s.weights, out); });
        } else {
            const auto solution = layout::solve_milp(graph, s.weights);
            auto write = [&](std::ostream& out) { layout::write_result_json(out, s, graph, solution); };
            if (options.output.empty()) write(std::cout);
            else write_file(options.output, write);
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "layout-opt: " << error.what() << '\n';
        return 1;
    }
}
