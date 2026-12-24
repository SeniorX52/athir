#!/usr/bin/env python3
"""Column-width version of the four-controller SITL kick test for the final report (IEEE, 3.45 in wide).
Reads sim/logs/kick_test_four.csv (the same data as kick_compare_four.py) and writes
quad/report/figures/sitl_kicks.pdf and .png. Colours follow the report: FL blue, SMC green, PID/stock orange dashed,
adaptive purple.

    python3 sim/tests/kick_report_fig.py
"""
import csv
import pathlib

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
LOGS = HERE.parent / "logs"
OUT = HERE.parent.parent / "report" / "figures"
KICKS = [("push", "(a) Push, 3 m/s sideways"), ("flick", "(b) Flick, 230°/s roll"),
         ("armtip", "(c) Arm tip, 260°/s yaw"), ("hard", "(d) Hard kick, 860°/s roll")]
LINES = [  # key, label, colour, style, width
    ("stock", "Stock PID", (0.85, 0.33, 0.10), "--", 1.0),
    ("ours", "Adaptive (geometric + L1)", (0.49, 0.18, 0.56), "-", 1.0),
    ("ours_fl", "I/O linearization", (0.00, 0.45, 0.74), "-", 1.1),
    ("ours_smc", "Sliding mode", (0.18, 0.55, 0.34), "-", 1.1),
]


def ckey(name):
    """Controller key: "ours", "ours_<variant>" or "stock". Logs written before 24 Dec 2026 used another name for
    the stock controller, so every name that is not one of ours counts as stock."""
    return name if name.startswith("ours") else "stock"


def load(name):
    data = {}
    with open(LOGS / name, newline="") as f:
        for row in csv.DictReader(f):
            try:
                float(row["t_s"])
            except (ValueError, KeyError, TypeError):
                continue
            data.setdefault((row["kick"], ckey(row["controller"])), []).append(row)
    return data


def main():
    plt.rcParams.update({"font.size": 6.5, "font.family": "DejaVu Sans", "axes.linewidth": 0.6,
                         "xtick.major.width": 0.5, "ytick.major.width": 0.5, "pdf.fonttype": 42})
    data = load("kick_test_four.csv")
    fig, axs = plt.subplots(2, 2, figsize=(3.45, 2.75))
    for ax, (k, title) in zip(axs.flat, KICKS):
        for c, label, col, ls, lw in LINES:
            rows = data.get((k, c))
            if not rows:
                continue
            t = [float(r["t_s"]) for r in rows]
            y = [float(r["yaw_change_deg"] if k == "armtip" else r["track_err_deg"]) for r in rows]
            ax.plot(t, y, ls, color=col, lw=lw, label=label)
        ax.set_title(title, loc="left", fontsize=6.5, pad=2)
        ax.set_xlim(-0.3, 4 if k != "armtip" else 5)
        ax.grid(alpha=0.25, lw=0.4)
        ax.axvline(0, color="#555", ls=":", lw=0.6)
        ax.tick_params(length=2, pad=1.5)
    axs[0, 0].set_ylabel("attitude error (°)", labelpad=1)
    axs[1, 0].set_ylabel("heading turned (°)", labelpad=1)
    for a in axs[1]:
        a.set_xlabel("time after the kick (s)", labelpad=1)
    # order: push, flick in the top row; arm tip, hard below (zip filled them in that order)
    h, l = axs[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", ncol=2, fontsize=6, frameon=False, handlelength=2.2,
               columnspacing=1.2, bbox_to_anchor=(0.5, -0.01))
    fig.tight_layout(pad=0.3, h_pad=0.6, w_pad=0.6, rect=(0, 0.1, 1, 1))
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / "sitl_kicks.pdf")
    fig.savefig(OUT / "sitl_kicks.png", dpi=250)
    print("wrote", OUT / "sitl_kicks.pdf")


if __name__ == "__main__":
    main()
