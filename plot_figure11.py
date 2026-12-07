"""Draw the symmetric two-output box-sorting experiments in Fig. 11 format."""

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path

import matplotlib as mpl
from matplotlib.figure import Figure


@dataclass
class Case:
    length: float
    width: float
    cost: float
    arms: list
    belts: list

    @property
    def outputs(self):
        return [(self.length, self.width / 2), (self.length, -self.width / 2)]

    @property
    def bounds(self):
        points = [(0, 0), *self.outputs, *self.arms]
        for start, end in self.belts:
            points.extend([start, end])
        xs, ys = zip(*points)
        return min(xs), max(xs), min(ys), max(ys)


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return value


def point(value):
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError("expected an [x, y] coordinate in metres")
    return tuple(number(v) for v in value)


def read_cases(path):
    with path.open(encoding="utf-8") as stream:
        data = json.load(stream)
    if not isinstance(data, dict) or not isinstance(data.get("cases"), list) or not data["cases"]:
        raise ValueError("expected a nonempty 'cases' array")

    cases = {}
    for index, item in enumerate(data["cases"], 1):
        try:
            length, width, cost = (number(item[k]) for k in ("length", "width", "cost"))
            if min(length, width) <= 0 or cost < 0:
                raise ValueError("length and width must be positive and cost nonnegative")
            if not all(isinstance(item[k], list) for k in ("arms", "belts")):
                raise ValueError("arms and belts must be arrays")
            arms = [point(pos) for pos in item["arms"]]
            belts = [(point(start), point(end)) for start, end in item["belts"]]
            if any(start == end for start, end in belts):
                raise ValueError("a belt needs two distinct endpoints")
            if (length, width) in cases:
                raise ValueError(f"duplicate case for length {length:g}, width {width:g}")
        except (ValueError, KeyError, TypeError) as error:
            raise ValueError(f"case {index}: {error}") from error
        cases[length, width] = Case(length, width, cost, arms, belts)
    return cases


def rule(ax, x1, y1, x2, y2):
    ax.plot([x1, x2], [y1, y2], color="black", linewidth=0.65, solid_capstyle="butt")


def draw_schematic(ax, y, half_height):
    x_in, x_out = 24, 95
    for sign in (-1, 1):
        target_y = y + sign * half_height
        ax.plot(x_out, target_y, "o", color="#00ad50", markersize=16)
        ax.text(x_out - 9, target_y - sign * 10, "Container", ha="right", va="center",
                family="sans-serif", fontsize=10, color="#008a43")
    ax.plot(x_in, y, "o", color="red", markersize=16)
    ax.text(x_in, y + 15, "Input", ha="center", va="bottom",
            family="sans-serif", fontsize=10, color="red")
    arrows = dict(arrowstyle="<->", color="#4169b0", lw=1.3, shrinkA=0, shrinkB=0)
    ax.annotate("", (x_out - 1, y), (x_in + 9, y), arrowprops=arrows)
    ax.annotate("", (x_out, y + half_height - 9), (x_out, y - half_height + 9),
                arrowprops=arrows)
    ax.text((x_in + x_out + 8) / 2, y + 4, "Length", ha="center", va="bottom",
            family="sans-serif", fontsize=10)
    ax.text(x_out + 7, y, "Width", va="center", family="sans-serif", fontsize=10)


def draw_case(ax, case, cx, cy, unit, dot):
    xmin, xmax, ymin, ymax = case.bounds
    origin_x = cx - unit * (xmin + xmax) / 2
    origin_y = cy - unit * (ymin + ymax) / 2

    def project(p):
        return origin_x + unit * p[0], origin_y + unit * p[1]

    for start, end in case.belts:
        xs, ys = zip(project(start), project(end))
        ax.plot(xs, ys, color="#800080", linewidth=dot / 2, solid_capstyle="butt")
    for points, color in ((case.arms, "#ffa500"), ([(0, 0)], "red"), (case.outputs, "green")):
        if points:
            xs, ys = zip(*(project(p) for p in points))
            ax.plot(xs, ys, linestyle="none", marker="o", markersize=dot,
                    markeredgewidth=0, color=color)


def make_figure(cases):
    lengths = sorted({c.length for c in cases.values()})
    widths = sorted({c.width for c in cases.values()})
    # Size each row and column for its widest layout, including equipment outside the ports.
    spans_x = dict.fromkeys(lengths, 0)
    spans_y = dict.fromkeys(widths, 0)
    for c in cases.values():
        xmin, xmax, ymin, ymax = c.bounds
        spans_x[c.length] = max(spans_x[c.length], xmax - xmin)
        spans_y[c.width] = max(spans_y[c.width], ymax - ymin)
    unit = min(46, 330 / sum(spans_x.values()), 330 / sum(spans_y.values()))
    columns = {length: span * unit + 30 for length, span in spans_x.items()}
    rows = {width: span * unit + 50 for width, span in spans_y.items()}
    dot = min(8.0, 0.4 * unit)

    table_left, row_label_width, header, bottom = 205, 34, 32, 7
    body_top = bottom + sum(rows.values())
    right = table_left + sum(columns.values())
    page_w, page_h = right + 5, body_top + header + 5
    fig = Figure(figsize=(page_w / 72, page_h / 72), facecolor="white")
    ax = fig.add_axes([0, 0, 1, 1], xlim=(0, page_w), ylim=(0, page_h), aspect="equal")
    ax.set_axis_off()

    draw_schematic(ax, (page_h + bottom) / 2, min(114, (page_h - 35) / 2))
    ax.text(8, bottom + 5, "(a)", fontsize=14, va="bottom")
    ax.text(table_left - row_label_width - 20, bottom + 5, "(b)", fontsize=14, va="bottom")

    label_x = table_left - row_label_width
    rule(ax, label_x, body_top + header, table_left, body_top)
    ax.text(label_x + 7, body_top + 4, "W", fontsize=12, va="bottom")
    ax.text(table_left - 5, body_top + header - 2, "L", fontsize=12, ha="right", va="top")
    x = table_left
    for length, size in columns.items():
        rule(ax, x, bottom, x, body_top + header)
        ax.text(x + size / 2, body_top + header / 2, f"{length:g}",
                fontsize=15, ha="center", va="center")
        x += size
    y = body_top
    for width, height in rows.items():
        rule(ax, label_x, y, right, y)
        ax.text(table_left - row_label_width / 2, y - height / 2, f"{width:g}",
                fontsize=15, ha="center", va="center")
        x = table_left
        for length, size in columns.items():
            cx = x + size / 2
            cell = cases.get((length, width))
            if cell is None:
                ax.text(cx, y - height / 2, "—", ha="center", va="center", color="#666666")
            else:
                draw_case(ax, cell, cx, y - height / 2 + 10, unit, dot)
                ax.text(cx, y - height + 4, f"({cell.cost:.2f})", fontsize=13,
                        ha="center", va="bottom")
            x += size
        y -= height
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="JSON file with layout cases")
    parser.add_argument("-o", "--output", type=Path, default=Path("figure11.svg"),
                        help="output .svg, .pdf or .png (default: figure11.svg)")
    args = parser.parse_args()
    fmt = args.output.suffix.lower().lstrip(".")
    if fmt not in {"svg", "pdf", "png"}:
        parser.error("output must end in .svg, .pdf or .png")
    try:
        cases = read_cases(args.input)
        with mpl.rc_context({"font.family": "serif", "font.serif": ["STIXGeneral", "DejaVu Serif"],
                             "svg.fonttype": "none", "svg.hashsalt": "layout-figure11",
                             "pdf.fonttype": 42}):
            figure = make_figure(cases)
            metadata = {"Date": None} if fmt == "svg" else None
            figure.savefig(args.output, format=fmt, dpi=300, metadata=metadata)
    except (ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
