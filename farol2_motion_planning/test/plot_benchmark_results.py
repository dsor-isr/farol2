#!/usr/bin/env python3
"""
plot_benchmark_results.py

Reads the CSVs produced by benchmark_planner.cpp and generates the figures
for the book chapter's computational-cost study:

  1. benchmark_degree_1veh_0obs.csv  -> time/failure vs. Bezier degree
                                         (1 vehicle, 0 obstacles)
  2. benchmark_vehicles_deg9_0obs.csv -> time/failure vs. number of vehicles
                                         (Bezier degree fixed at 9, 0 obstacles)

For each sweep, produces three plots:
  - average solve time over successful trials
  - failure rate (%)
  - worst-case (max) solve time over successful trials

Usage:
    python3 plot_benchmark_results.py [--indir DIR] [--outdir DIR]

Requires: pandas, matplotlib
"""

import argparse
import datetime
import os
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
from matplotlib.patches import Patch


def _box_legend_handles(color):
    return [
        Patch(facecolor=color, alpha=0.4, edgecolor=color, label="Q1–Q3"),
        Line2D([0], [0], color="black", label="Median"),
        Line2D([0], [0], color=color, marker="_", label="Whiskers"),
    ]


def _draw_boxes(ax, df, x_col, prefix, offset, width, color):
    d = df[df[f"{prefix}_q1"].notna()]
    stats = []
    for _, r in d.iterrows():
        stats.append(dict(
            q1=r[f"{prefix}_q1"],
            med=r[f"{prefix}_median"],
            q3=r[f"{prefix}_q3"],
            whislo=r[f"{prefix}_whisker_low"],
            whishi=r[f"{prefix}_whisker_high"],
        ))
    ax.bxp(
        stats,
        positions=d[x_col].to_numpy() + offset,
        widths=width,
        showmeans=False,
        showfliers=False,
        manage_ticks=False,
        patch_artist=True,
        boxprops=dict(facecolor=color, alpha=0.4, edgecolor=color),
        medianprops=dict(color="black"),
        whiskerprops=dict(color=color),
        capprops=dict(color=color),
    )


def plot_sweep_boxplots(csv_path, x_col, x_label, outdir):
    if not os.path.exists(csv_path):
        print(f"[skip] {csv_path} not found")
        return

    df = pd.read_csv(csv_path).sort_values(x_col)
    base = os.path.splitext(os.path.basename(csv_path))[0]
    xs = df[x_col].to_numpy()
    w = 0.3

    # --- Solve time: centralized vs. individual + deconfliction ---
    fig, ax = plt.subplots(figsize=(6, 3))
    _draw_boxes(ax, df, x_col, "box_time", -0.2, w, "C0")
    _draw_boxes(ax, df, x_col, "box_time_strategy", 0.2, w, "firebrick")
    ax.set_xticks(xs)
    ax.set_xlabel(x_label)
    ax.set_ylabel("Solver time [ms]\n(successful trials)")
    ax.grid(True, linewidth=0.4, alpha=0.5)
    #ax.legend(handles=_box_legend_handles("C0"), loc="upper center",
    #          bbox_to_anchor=(0.5, -0.28), ncol=3, frameon=False)
    ax.legend(handles=[Patch(facecolor="C0", alpha=0.4, edgecolor="C0", label="Regular approach"),
       Patch(facecolor="firebrick", alpha=0.4, edgecolor="firebrick",
             label="Individual + deconfliction")])
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, f"{base}_box_time.png"), dpi=300,
                bbox_inches="tight")
    plt.close(fig)

    # # --- Increase in optimality ---
    # fig, ax = plt.subplots(figsize=(6, 3))
    # _draw_boxes(ax, df, x_col, "box_percentage", "avg_percentage_strategy", 0.0, 0.5, "C0")
    # ax.set_xticks(xs)
    # ax.set_xlabel(x_label)
    # ax.set_ylabel("Increase in optimality [%]")
    # ax.grid(True, linewidth=0.4, alpha=0.5)
    # fig.tight_layout()
    # fig.savefig(os.path.join(outdir, f"{base}_box_percentage.png"), dpi=300)
    # plt.close(fig)


plt.rcParams.update({
    "font.size": 9,
    "axes.labelsize": 9,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
})

def plot_degree_boxplot(csv_path, x_col, x_label, outdir):

    if not os.path.exists(csv_path):
        print(f"[skip] {csv_path} not found")
        return
    
    df = pd.read_csv(csv_path).sort_values(x_col)
    base = os.path.splitext(os.path.basename(csv_path))[0]
    d = df[df["box_time_q1"].notna()]

    stats = [dict(q1=r["box_time_q1"], med=r["box_time_median"], q3=r["box_time_q3"],
                  whislo=r["box_time_whisker_low"], whishi=r["box_time_whisker_high"])
             for _, r in d.iterrows()]
    xs = d[x_col].to_numpy()

    fig, ax = plt.subplots(figsize=(4.8, 3))
    ax.bxp(stats, positions=xs, widths=0.5,
           showmeans=False, showfliers=False, manage_ticks=False, patch_artist=True,
           boxprops=dict(facecolor="C0", alpha=0.4, edgecolor="C0"),
           medianprops=dict(color="black"),
           whiskerprops=dict(color="C0"), capprops=dict(color="C0"))

    for x, s in zip(xs, stats):
        ax.annotate(f"{s['med']:.1f}", (x, s["whishi"]), xytext=(0, 2),
                    textcoords="offset points", ha="center", va="bottom",
                    fontsize=6, color="black")

    ax.set_xticks(xs)
    ax.set_xlabel(x_label)
    ax.set_ylabel("Solver time [ms]")
    ax.margins(y=0.08)
    ax.grid(True, linewidth=0.4, alpha=0.5)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, f"{base}_box_time.png"), dpi=300, bbox_inches="tight")
    plt.close(fig)


def _fmt_ms(v):
    return f"{v:.1f}" if v < 10 else f"{v:.0f}"

def plot_vehicles_boxplot(csv_path, x_col, x_label, outdir,
                          annotate_x=(1, 5, 10, 15),
                          yscale="log"):
    if not os.path.exists(csv_path):
        print(f"[skip] {csv_path} not found")
        return
    df = pd.read_csv(csv_path).sort_values(x_col)
    base = os.path.splitext(os.path.basename(csv_path))[0]

    fig, ax = plt.subplots(figsize=(4.8, 3))
    for prefix, offset, color in (("box_time", -0.2, "C0"),
                                  ("box_time_strategy", 0.2, "firebrick")):
        d = df[df[f"{prefix}_q1"].notna()]
        stats = [dict(q1=r[f"{prefix}_q1"], med=r[f"{prefix}_median"], q3=r[f"{prefix}_q3"],
                      whislo=r[f"{prefix}_whisker_low"], whishi=r[f"{prefix}_whisker_high"])
                 for _, r in d.iterrows()]
        xs = d[x_col].to_numpy()
        ax.bxp(stats, positions=xs + offset, widths=0.3,
               showmeans=False, showfliers=False, manage_ticks=False, patch_artist=True,
               boxprops=dict(facecolor=color, alpha=0.4, edgecolor=color),
               medianprops=dict(color="black"),
               whiskerprops=dict(color=color), capprops=dict(color=color))
        for x, s in zip(xs, stats):
            if x in annotate_x:
                ax.annotate(_fmt_ms(s["med"]), (x + offset, s["whishi"]), xytext=(0, 2),
                            textcoords="offset points", ha="center", va="bottom",
                            fontsize=6, color=color)

    ax.set_yscale(yscale)
    ax.set_xticks(df[x_col].to_numpy())
    ax.set_xlabel(x_label)
    ax.set_ylabel("Solver time [ms]")
    ax.margins(y=0.08)
    ax.grid(True, which="both", linewidth=0.3, alpha=0.4)
    ax.legend(handles=[
        Patch(facecolor="C0", alpha=0.4, edgecolor="C0", label="Regular approach"),
        Patch(facecolor="firebrick", alpha=0.4, edgecolor="firebrick",
              label="Individual + deconfliction")], loc="upper left")
    fig.tight_layout()

    suffix = "log" if yscale == "log" else "linear"
    fig.savefig(os.path.join(outdir, f"{base}_box_time_{suffix}.png"),
                dpi=300, bbox_inches="tight")
    plt.close(fig)

def plot_sweep(csv_path, x_col, x_label, title_prefix, outdir):
    if not os.path.exists(csv_path):
        print(f"[skip] {csv_path} not found")
        return

    df = pd.read_csv(csv_path)
    df = df.sort_values(x_col)

    base = os.path.splitext(os.path.basename(csv_path))[0]

    # # --- Average solve time (successful trials only) ---
    # fig, ax = plt.subplots(figsize=(6, 3))
    # ax.plot(df[x_col], df["avg_time_success_ms"], marker="o", ms=3)
    # # ax.fill_between(
    # #     df[x_col],
    # #     df["avg_time_success_ms"] - df["std_time_success_ms"].fillna(0),
    # #     df["avg_time_success_ms"] + df["std_time_success_ms"].fillna(0),
    # #     alpha=0.2,
    # # )
    # ax.set_xlabel(x_label)
    # ax.set_ylabel("Average solver time [ms]\n(successful trials)")
    # #ax.set_title(f"{title_prefix}: average solve time")
    # ax.grid(True, linewidth=0.4, alpha=0.5)
    # fig.tight_layout()
    # fig.savefig(os.path.join(outdir, f"{base}_avg_time.png"), dpi=300)
    # plt.close(fig)

    # # --- Failure rate ---
    # fig, ax = plt.subplots(figsize=(6, 3))
    # ax.plot(df[x_col], df["failure_pct"], marker="o", color="firebrick")
    # ax.set_xlabel(x_label)
    # ax.set_ylabel("Failure rate [%]")
    # #ax.set_title(f"{title_prefix}: failure rate")
    # ax.set_ylim(bottom=0)
    # ax.grid(True, linewidth=0.4, alpha=0.5)
    # fig.tight_layout()
    # fig.savefig(os.path.join(outdir, f"{base}_failure_rate.png"), dpi=300)
    # plt.close(fig)

    # # --- Worst-case solve time (successful trials only) ---
    # fig, ax = plt.subplots(figsize=(6, 3))
    # ax.plot(df[x_col], df["worst_time_success_ms"], marker="o", color="darkorange")
    # ax.set_xlabel(x_label)
    # ax.set_ylabel("Worst-case solve time [ms]\n(successful trials)")
    # #ax.set_title(f"{title_prefix}: worst-case solve time")
    # ax.grid(True, linewidth=0.4, alpha=0.5)
    # fig.tight_layout()
    # fig.savefig(os.path.join(outdir, f"{base}_worst_time.png"), dpi=300)
    # plt.close(fig)


    # --- Average solve time (successful trials only) ---
    fig, ax = plt.subplots(figsize=(6, 3))
    ax.plot(df[x_col], df["avg_time_success_ms"], marker="o", label="Centralized")
    ax.fill_between(
        df[x_col],
        df["avg_time_success_ms"] - df["std_time_success_ms"].fillna(0),
        df["avg_time_success_ms"] + df["std_time_success_ms"].fillna(0),
        alpha=0.2,
    )
    ax.plot(df[x_col], df["avg_time_success_ms_strategy"], marker="o", color="firebrick", label="Individual + deconfliction")
    ax.fill_between(
        df[x_col],
        df["avg_time_success_ms_strategy"] - df["std_time_success_ms_strategy"].fillna(0),
        df["avg_time_success_ms_strategy"] + df["std_time_success_ms_strategy"].fillna(0),
        alpha=0.2, color="firebrick"
    )
    ax.set_xlabel(x_label)
    ax.set_ylabel("Average solver time [ms]\n(successful trials)")
    ax.grid(True, linewidth=0.4, alpha=0.5)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, f"{base}_avg_time.png"), dpi=300)
    plt.close(fig)
    
    # --- Failure rate ---
    fig, ax = plt.subplots(figsize=(6, 3))
    ax.plot(df[x_col], df["failure_pct"], marker="o")
    ax.plot(df[x_col], df["failure_pct_strategy"], marker="o", color="firebrick")
    ax.set_xlabel(x_label)
    ax.set_ylabel("Failure rate [%]")
    #ax.set_title(f"{title_prefix}: failure rate")
    ax.set_ylim(bottom=0)
    ax.grid(True, linewidth=0.4, alpha=0.5)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, f"{base}_failure_rate.png"), dpi=300)
    plt.close(fig)
    
    # --- Average solve time (successful trials only) ---
    fig, ax = plt.subplots(figsize=(6, 3))
    ax.plot(df[x_col], df["avg_percentage_strategy"], marker="o")
    ax.fill_between(
        df[x_col],
        df["avg_percentage_strategy"] - df["std_percentage_strategy"].fillna(0),
        df["avg_percentage_strategy"] + df["std_percentage_strategy"].fillna(0),
        alpha=0.2,
    )
    ax.set_xlabel(x_label)
    ax.set_ylabel("Average increase in optimality [%]\n")
    #ax.set_title(f"{title_prefix}: average solve time")
    ax.grid(True, linewidth=0.4, alpha=0.5)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, f"{base}_avg_percentage.png"), dpi=300)
    plt.close(fig)
    
    # --- Worst-case solve time (successful trials only) ---
    fig, ax = plt.subplots(figsize=(6, 3))
    ax.plot(df[x_col], df["worst_percentage_strategy"], marker="o", color="darkorange")
    ax.set_xlabel(x_label)
    ax.set_ylabel("Worst increase in optimality [%]\n")
    #ax.set_title(f"{title_prefix}: worst-case solve time")
    ax.grid(True, linewidth=0.4, alpha=0.5)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, f"{base}_worst_percentage.png"), dpi=300)
    plt.close(fig)

RESULTS_DIR = "/home/dsor-gorka/dsor/colcon_ws_mDrivers/src/farol2/farol2_motion_planning/test/results"


def main():
    parser = argparse.ArgumentParser()
   
    parser.add_argument(
        "--date",
        default=datetime.date.today().isoformat(),
        help="date tag matching the CSV filenames, format YYYY-MM-DD (default: today)",
    )

    parser.add_argument(
        "--sweep",
        choices=["degree", "vehicles"],
        required=True,
        help="Sweep type: degree or vehicles",
    )
    parser.add_argument(
        "--fixed",
        type=int,
        required=True,
        help="Fixed degree for a vehicle sweep, or fixed number of vehicles for a degree sweep",
    )

    parser.add_argument(
        "--folder",
        default="",
        help="subfolder inside RESULTS_DIR/<date> (default: none)",
    )
    args = parser.parse_args()

    indir = os.path.join(RESULTS_DIR, args.date, args.folder)
    outdir = os.path.join(indir, "figures")
    os.makedirs(outdir, exist_ok=True)

    if args.sweep == "degree":
        # Sweep the Bézier degree, keeping the number of vehicles fixed.
        csv_path = os.path.join(
            indir, f"benchmark_{args.date}_original_plot_degree_{args.fixed}veh.csv"
        )
        x_col = "bezier_degree"
        x_label = "Bézier curve degree"
        title_prefix = f"{args.fixed} vehicle(s), 0 obstacles"
        plot_degree_boxplot(csv_path, x_col, x_label, outdir)

    else:
        # Sweep the number of vehicles, keeping the Bézier degree fixed.
        csv_path = os.path.join(
            indir, f"benchmark_{args.date}_original_plot_vehicles_deg{args.fixed}.csv"
        )
        x_col = "n_vehicles"
        x_label = "Number of vehicles"
        title_prefix = f"Bézier degree = {args.fixed}, 0 obstacles"
        plot_vehicles_boxplot(csv_path, x_col, x_label, outdir, yscale="linear")

    # plot_sweep(
    #     csv_path=csv_path,
    #     x_col=x_col,
    #     x_label=x_label,
    #     title_prefix=title_prefix,
    #     outdir=outdir,
    # )

    # plot_sweep_boxplots(
    #     csv_path=csv_path,
    #     x_col=x_col,
    #     x_label=x_label,
    #     outdir=outdir,
    # )

if __name__ == "__main__":
    main()