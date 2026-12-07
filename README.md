# Layout

This repository is an unmaintained research artifact accompanying [*Budget-optimal multi-robot layout design for box sorting* (IROS 2025)](https://doi.org/10.1109/IROS60139.2025.11246555).

## C++ layout optimizer

`layout-opt` minimizes the normalized cost of the hardware needed to deliver one box to each output from a common input at `(0, 0)`. It constructs the reachability graph, selects equipment with a mixed-integer linear program, and exports the purchased equipment, junctions, and a route for each box. It uses C++17 and the selected solver SDK. The build does not fetch dependencies.

### Build

Install the [HiGHS C++ SDK](https://ergo-code.github.io/HiGHS/dev/installation/) (tested with 1.14.0), then configure and build. If HiGHS is already on the CMake search path, omit `CMAKE_PREFIX_PATH`.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="/path/to/highs"
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

The commands below use a single-configuration build. With Visual Studio on Windows the executable is `.\build\Release\layout-opt.exe`.

Two other build options are available. Set `-DLAYOUT_SOLVER=GUROBI` and point `GUROBI_HOME` to a local SDK to use Gurobi with a valid license. Set `-DLAYOUT_SOLVER=LP_ONLY` to build an LP exporter and inspect model sizes using only a C++ compiler and CMake.

### Solve

```sh
# Figure 11, length 4 m and width 1 m. Expected hardware budget: 2.50.
./build/layout-opt --figure11 4 1 -o layout.json
python plot_figure11.py layout.json -o layout.svg

# Table II payload scene. Each --box gives x, y (metres) and mass (kg).
./build/layout-opt --box 2 4 16 --box 2 -4 16 --box 8 0 4 -o payload.json
```

Use repeated `--target X Y` for arbitrary outputs in the UR5e/conveyor experiment. Repeated `--box X Y KG` enables the payload experiment with both UR5e (5 kg) and IRB4600 (40 kg). These profiles preserve the original experiments' reachability rules. The UR5e-only case uses a square pickup window. The payload case uses circular pickup regions and permits direct mixed-arm transfers from IRB4600 to UR5e. Same-type arm handoffs are bidirectional. The model uses geometric reachability parameters and performs no trajectory or collision optimization.

The default grid interval is 0.5 m. Use `--spacing` to change it and `--cost NAME VALUE` to change an equipment price. Belt material is priced per metre; a selected inline connection credits one shared motor. For example, `--cost turn 0.2 --cost switch 0.4` quadruples the two junction prices. Use `--help` for the other price names. On any scene, replace `-o result.json` with `--stats` to inspect its size or `--lp model.lp` to export the model without solving.

The JSON `cost` is the solver objective. Equipment costs plus the entries in `inline_junctions` reconstruct it. For each output, `routes[].equipment_ids` refers to the purchased equipment in traversal order. The exporter follows positive flow for that box and checks the load rating at each step. A solve that fails to prove optimality returns a nonzero exit code.

For the three outputs above, the following values can be used to check a build against the original experiments. Both cases have 324,944 binary variables and 974,832 continuous flow variables. Independent HiGHS solves reproduced the original Gurobi budgets.

| Box masses in output order (kg) | Constraints | Optimal budget |
| --- | ---: | ---: |
| 16, 16, 4 | 1,005,896 | 7.524264068712 |
| 4, 4, 16 | 1,005,539 | 7.524264068712 |

To regenerate the full comparison from new solves, run the two commands below. The supplied `examples/figure11.json` records the published reference. Multiple layouts can share an optimal budget.

```sh
python examples/solve_figure11.py ./build/layout-opt -o solved.json
python plot_figure11.py solved.json -o solved.svg
```

In the release check, HiGHS proved optimality in 15 of the 16 scenes and matched the published budgets to two decimal places. For the 8 × 8 m scene, the published layout was verified feasible at a cost of 5.797056 (5.80 rounded). The independent solve was stopped after ten minutes with global optimality still unverified. The script itself has no time limit.

## Figure 11

![Input and output geometry alongside sixteen equipment layouts, arranged by length and width.](examples/figure11.svg)

Panel (a) defines the scene geometry. In panel (b), columns give the length in metres and rows give the width in metres. Red marks the input, green the two outputs, orange the UR5e bases, and purple the conveyor belts. Every cell uses the same spatial scale. Parentheses show the normalized hardware cost.

The [example data](examples/figure11.json) records the 16 published layouts. Equipment positions and belt endpoints were read from the figure on its 0.5 m grid, and costs were transcribed to the two decimal places shown in the paper.

### Render a figure

The plots were tested with Python 3.9 and Matplotlib 3.7.1. Run the following from the repository root.

```sh
python plot_figure11.py examples/figure11.json -o figure11.pdf
```

The output extension selects vector PDF, vector SVG, or 300 dpi PNG. The plotter reads local JSON and runs independently of Gurobi and the lab software.

### Plot a new result

Supply one entry per solved `(length, width)` pair. Coordinates are in metres, relative to the input at `(0, 0)`. The plotter places the outputs at `(length, +width/2)` and `(length, -width/2)`.

```json
{
  "cases": [{
    "length": 4, "width": 1, "cost": 2.50,
    "arms": [[0.5, 0], [3.5, 0]],
    "belts": [[[1, 0], [3, 0]]]
  }]
}
```

Each arm is a base position. Each belt is a pair of endpoints. For a bend or branch, give the straight segments a shared endpoint. Supply the objective value from the solver as `cost`. Lengths and widths are sorted automatically, and a dash marks a missing combination.
