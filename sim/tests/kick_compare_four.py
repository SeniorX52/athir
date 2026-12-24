#!/usr/bin/env python3
"""The four attitude controllers on the same SITL kicks: the stock PID, ours (geometric + L1 adaptive), the team's
I/O linearization (Euler-angle FL in tracking form, CC3_LAW=2) and the team's sliding mode control (CC3_LAW=3).
Reads sim/logs/kick_test_four.csv and kick_test_four_pose.csv (sim/tests/kick_test.py ... --tag _four)
and writes sim/logs/kick_test_four.png and kick_test_four_summary.txt.

    python3 sim/tests/kick_compare_four.py
"""
import csv
import math
import pathlib
import statistics as st

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

LOGS = pathlib.Path(__file__).resolve().parent.parent / "logs"
KICKS = [("push", "Push from the left side (3 m/s)"), ("flick", "Flick under the left arms (230°/s roll)"),
         ("armtip", "Kick on an arm tip (3 m/s + 260°/s yaw)"), ("hard", "Hard kick (4.5 m/s + 860°/s roll)")]
LINES = [  # controller key, label, colour, style
    ("stock", "Stock PID (default)", "#2a6fdb", "-"),
    ("ours", "Adaptive: geometric + L1 (ours)", "#e8692e", "-"),
    ("ours_fl", "I/O linearization (team, LAW 2)", "#7b3fa0", "-"),
    ("ours_smc", "Sliding mode (team, LAW 3)", "#2e8b57", "-"),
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


def hover_jitter(pose):
    """PWM spread of each motor about its own mean in the second before each kick, averaged (us)."""
    out = {}
    for c, *_ in LINES + [("ours_smcthin",)]:
        vals = []
        for k, _ in KICKS:
            rows = [r for r in pose.get((k, c), []) if r["src"] == "mot" and float(r["t_s"]) < -0.05]
            if len(rows) < 10:
                continue
            for m in ("v1", "v2", "v3", "v4"):
                vals.append(st.pstdev(float(r[m]) for r in rows))
        out[c] = sum(vals) / len(vals) if vals else math.nan
    return out


def main():
    data = load("kick_test_four.csv")
    pose = load("kick_test_four_pose.csv")
    fig, axs = plt.subplots(len(KICKS), 2, figsize=(13, 13))
    for i, (k, title) in enumerate(KICKS):
        for c, label, col, ls in LINES:
            rows = data.get((k, c))
            if not rows:
                continue
            t = [float(r["t_s"]) for r in rows]
            left = [float(r["yaw_change_deg"] if k == "armtip" else r["track_err_deg"]) for r in rows]
            right = [float(r["distance_m"]) for r in rows]
            axs[i, 0].plot(t, left, ls, color=col, lw=1.6, label=label)
            axs[i, 1].plot(t, right, ls, color=col, lw=1.6, label=label)
        axs[i, 0].set_title(title, loc="left", fontsize=10)
        axs[i, 0].set_ylabel("heading turned (°)" if k == "armtip" else "off the target attitude (°)")
        axs[i, 1].set_ylabel("distance from hover spot (m)")
        axs[i, 0].set_xlim(-0.5, 6)
        axs[i, 1].set_xlim(-0.5, 10)
        for a in axs[i]:
            a.grid(alpha=0.3)
            a.axvline(0, color="#555", ls=":", lw=0.8)
    axs[-1, 0].set_xlabel("seconds after the kick")
    axs[-1, 1].set_xlabel("seconds after the kick")
    axs[0, 1].legend(loc="upper right", fontsize=8.5)
    fig.suptitle("ATHIR SITL kick test: the four attitude controllers, same kicks, same position and height hold",
                 fontsize=12, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(LOGS / "kick_test_four.png", dpi=110)

    # summary table from kick_test_four.txt (the test's own numbers) + hover jitter
    table = {}
    lines = (LOGS / "kick_test_four.txt").read_text(encoding="utf-8").splitlines()
    cols = next(l for l in lines if l.startswith("columns:"))[9:].split(", ")
    for l in lines:
        p = l.split()
        if len(p) == len(cols) + 2 and p[0] in dict(KICKS):
            table[(p[0], ckey(p[1]))] = dict(zip(cols, (float(x) for x in p[2:])))
    jit = hover_jitter(pose)
    out = ["Knocked off the target attitude (deg, lower is better); arm tip: heading left turned at the end (deg);",
           "hard: seconds to get back within 0.5 m of the hover spot (10 = not within the 10 s window);",
           "hover jitter: PWM spread of each motor in the second before each kick (us)", ""]
    out.append(f"{'controller':<34}{'push':>7}{'flick':>7}{'armtip':>8}{'heading':>9}{'hard':>7}{'back_s':>8}"
               f"{'jitter':>8}{'handbacks':>11}")
    for c, label, *_ in LINES + [("ours_smcthin", "Sliding mode, thin layer Phi 0.2")]:
        r = {k: table.get((k, c), {}) for k, _ in KICKS}
        hb = int(sum(r[k].get("handbacks", 0) for k, _ in KICKS))
        out.append(f"{label:<34}{r['push'].get('knocked_deg', math.nan):>7.2f}{r['flick'].get('knocked_deg', math.nan):>7.2f}"
                   f"{r['armtip'].get('knocked_deg', math.nan):>8.2f}{r['armtip'].get('heading_end_deg', math.nan):>9.2f}"
                   f"{r['hard'].get('knocked_deg', math.nan):>7.2f}{r['hard'].get('back_05m_s', math.nan):>8.2f}"
                   f"{jit.get(c, math.nan):>8.2f}{hb:>11d}")
    (LOGS / "kick_test_four_summary.txt").write_text("\n".join(out) + "\n", encoding="utf-8")
    print("\n".join(out))
    print("wrote", LOGS / "kick_test_four.png")


if __name__ == "__main__":
    main()
