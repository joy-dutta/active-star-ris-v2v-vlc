"""Plot the manuscript figures from the released experiment CSV files."""

import argparse
import csv
from pathlib import Path
from statistics import mean

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.lines import Line2D
from matplotlib.ticker import PercentFormatter, StrMethodFormatter


FIGURE_WIDTH = 7.15
INK = "#162b3d"
GRID = "#d9e2e9"
TEAL = "#176c73"
BLUE = "#376fa1"
CASES = {"straight": "Straight", "turning": "Turn", "bus": "Turn + bus"}
CONFIGURATIONS = [(1024, "passive"), (1024, "active"), (4096, "passive"), (4096, "active")]


def read_csv(path):
    with path.open(newline="", encoding="utf-8-sig") as source:
        return list(csv.DictReader(source))


def save_figure(figure, output_dir, name):
    figure.savefig(output_dir / f"{name}.pdf", metadata={"CreationDate": None})
    figure.savefig(output_dir / f"{name}.png", dpi=600)
    plt.close(figure)


def draw_sizing_and_allocation(results_dir, output_dir):
    sizing = read_csv(results_dir / "analytical_design" / "closed_form_counts.csv")
    allocation = read_csv(results_dir / "signalized_corner" / "allocation_choices.csv")
    example = [
        row for row in sizing
        if float(row["divergence_rad"]) == 0.12
        and float(row["target_mbps"]) == 2.0
        and row["mode"] == "active"
    ]

    figure, (counts, costs) = plt.subplots(1, 2, figsize=(FIGURE_WIDTH, 2.76), layout="constrained")
    gains = [(1, BLUE, "-"), (4, TEAL, "--"), (10, "#af542e", "-.")]
    legend = []
    for gain, color, linestyle in gains:
        rows = sorted(
            (row for row in example if int(row["gain"]) == gain),
            key=lambda row: float(row["receiver_distance_m"]),
        )
        distance = [float(row["receiver_distance_m"]) for row in rows]
        analytical = [int(row["closed_form_count"]) for row in rows]
        numerical = [int(row["numerical_count"]) for row in rows]
        line, = counts.plot(distance, analytical, color=color, linestyle=linestyle, label=f"Gain {gain}")
        counts.plot(distance, numerical, linestyle="none", marker="o", ms=4.3,
                    mfc="white", mec=color, mew=1.05)
        legend.append(line)
    legend.append(Line2D([], [], color=INK, linestyle="none", marker="o", mfc="white",
                         ms=4.3, label="Direct search"))
    counts.legend(handles=legend, loc="upper left", ncols=2, columnspacing=0.9)
    counts.set(title="(a) Single-link tile sizing", xlabel="Panel-to-receiver distance (m)",
               ylabel="Required tiles", xticks=[10, 15, 20, 25, 30, 35, 40])
    counts.set_ylim(bottom=0)
    counts.yaxis.set_major_formatter(StrMethodFormatter("{x:,.0f}"))

    subsets = [[row for row in allocation if row["case"] == case] for case in CASES]
    subsets.append(allocation)
    reductions = [
        100 * (1 - mean(float(row["normalized_exact_cost"]) for row in rows)
                   / mean(float(row["normalized_fixed_max_gain_cost"]) for row in rows))
        for rows in subsets
    ]
    labels = [*CASES.values(), "All cases"]
    ticks = [f"{label}\n{len(rows)} poses" for label, rows in zip(labels, subsets)]
    bars = costs.bar(ticks, reductions, color=[BLUE, BLUE, BLUE, TEAL], width=0.55, zorder=3)
    costs.bar_label(bars, labels=[f"{value:.2f}%" for value in reductions], padding=3)
    costs.set(title="(b) Savings over fixed maximum gain", ylabel="Mean modeled cost reduction (%)",
              ylim=(0, 2.85), yticks=[0, 0.5, 1.0, 1.5, 2.0, 2.5])
    costs.yaxis.set_major_formatter(StrMethodFormatter("{x:g}"))
    save_figure(figure, output_dir, "sizing_and_allocation")


def draw_moving_feasibility(results_dir, output_dir):
    optical = read_csv(results_dir / "signalized_corner" / "optical_summary.csv")
    entries = {(row["case"], int(row["tiles"]), row["mode"]): row for row in optical}
    drive_shares = []
    for tiles, mode in CONFIGURATIONS:
        drive_shares.append([
            int(entries[case, tiles, mode]["episodes_joint_pass"])
            / int(entries[case, tiles, mode]["episodes"])
            for case in CASES
        ])

    figure, (drives, samples) = plt.subplots(1, 2, figsize=(FIGURE_WIDTH, 2.7), layout="constrained")
    colors = LinearSegmentedColormap.from_list("joint_windows", ["#edf4f5", TEAL])
    x_edges = [position - 0.5 for position in range(len(CASES) + 1)]
    y_edges = [position - 0.5 for position in range(len(CONFIGURATIONS) + 1)]
    drives.pcolormesh(x_edges, y_edges, drive_shares, vmin=0, vmax=1, cmap=colors,
                      edgecolors="white", linewidth=0.8)
    drives.invert_yaxis()
    drives.set(title="(a) Drives with a joint window", yticks=range(len(CONFIGURATIONS)),
               yticklabels=[f"{tiles:,} {mode}" for tiles, mode in CONFIGURATIONS],
               xticks=range(len(CASES)), xticklabels=list(CASES.values()))
    drives.tick_params(axis="both", length=0)
    drives.grid(False)
    for spine in drives.spines.values():
        spine.set_visible(False)
    for y, shares in enumerate(drive_shares):
        for x, share in enumerate(shares):
            drives.text(x, y, f"{share:.0%}", ha="center", va="center",
                        color="white" if share > 0.55 else INK)

    active = [entries[case, 4096, "active"] for case in CASES]
    pass_counts = [int(row["passes_common"]) for row in active]
    sample_counts = [int(row["common"]) for row in active]
    sample_shares = [passed / count for passed, count in zip(pass_counts, sample_counts)]
    bars = samples.bar(list(CASES.values()), sample_shares, width=0.58, color=TEAL, zorder=3)
    samples.bar_label(bars, labels=[f"{share:.1%}\n({passed}/{count})" for share, passed, count
                                    in zip(sample_shares, pass_counts, sample_counts)], padding=3)
    samples.set(title="(b) Joint passes at 4,096 active tiles",
                ylabel="Samples meeting both targets", ylim=(0, 1.14),
                yticks=[0, 0.25, 0.50, 0.75, 1.0])
    samples.yaxis.set_major_formatter(PercentFormatter(xmax=1))
    save_figure(figure, output_dir, "moving_joint_feasibility")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results-dir", required=True, type=Path, help="Repository results directory")
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent / "figures")
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 8.4, "text.color": INK,
        "axes.labelcolor": INK, "xtick.color": INK, "ytick.color": INK,
        "axes.titlesize": 9, "axes.titleweight": "bold", "axes.titlelocation": "left",
        "axes.titlepad": 8, "axes.spines.top": False, "axes.spines.right": False,
        "axes.edgecolor": "#7c91a0", "axes.grid": True, "axes.grid.axis": "y",
        "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True,
        "legend.fontsize": 7.4, "legend.frameon": False, "lines.linewidth": 1.5,
        "pdf.fonttype": 42, "figure.constrained_layout.w_pad": 0.10,
        "figure.constrained_layout.h_pad": 0.07, "figure.constrained_layout.wspace": 0.03,
    })
    draw_sizing_and_allocation(args.results_dir, args.output_dir)
    draw_moving_feasibility(args.results_dir, args.output_dir)


if __name__ == "__main__":
    main()
