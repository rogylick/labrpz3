#!/usr/bin/env python3
import csv
import os
import sys

if not os.environ.get("DISPLAY"):
    import matplotlib
    matplotlib.use("Agg")

import matplotlib.pyplot as plt


def parse_series_arg(arg: str):
    if ":" in arg:
        path, label = arg.rsplit(":", 1)
        if len(path) == 1 and os.name == "nt":
            return arg, os.path.basename(arg)
        return path, label
    return arg, os.path.basename(arg)


def load_csv(path: str):
    t_vals, x_vals, v_vals, target_vals = [], [], [], []
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            t_vals.append(float(row["t"]))
            x_vals.append(float(row["x"]))
            v_vals.append(float(row["v"]))
            if "x_target" in row:
                target_vals.append(float(row["x_target"]))
    return t_vals, x_vals, v_vals, target_vals


def main():
    if len(sys.argv) < 3:
        print(
            "Usage: plot_results.py <output.png> <csv1:label1> [csv2:label2 ...]",
            file=sys.stderr,
        )
        sys.exit(1)

    output_png = sys.argv[1]
    series_args = sys.argv[2:]

    fig, (ax_pos, ax_vel) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    target_plotted = False

    for arg in series_args:
        csv_path, label = parse_series_arg(arg)
        t_vals, x_vals, v_vals, target_vals = load_csv(csv_path)
        ax_pos.plot(t_vals, x_vals, linewidth=2.0, label=label)
        ax_vel.plot(t_vals, v_vals, linewidth=2.0, label=label)

        if target_vals and not target_plotted:
            ax_pos.plot(
                t_vals,
                target_vals,
                linestyle="--",
                color="black",
                linewidth=1.2,
                label="Цільове x_target",
            )
            target_plotted = True

    ax_pos.set_ylabel("Положення x(t), рад")
    ax_pos.set_title("Перехідні процеси П-регулятора приводу суглоба")
    ax_pos.grid(True, linestyle=":", alpha=0.7)
    ax_pos.legend(loc="best")

    ax_vel.set_xlabel("Час t, с")
    ax_vel.set_ylabel("Швидкість v(t), рад/с")
    ax_vel.grid(True, linestyle=":", alpha=0.7)
    ax_vel.legend(loc="best")

    plt.tight_layout()
    plt.savefig(output_png, dpi=150)
    print(f"Saved plot to {output_png}")


if __name__ == "__main__":
    main()
