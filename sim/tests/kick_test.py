#!/usr/bin/env python3
"""Kick the hovering ATHIR from one side: the stock controller vs ours, on the SITL copy of the real drone.

    python3 sim/tests/kick_test.py           (needs the firmware running in SITL on tcp:127.0.0.1:5760)

It hovers in Loiter at 15 m with the gamepad sticks centred and gives every kick twice: first with the firmware's own
attitude controller, then with ours switched on by aux function 109 (as the Pi does). The outer loops (position and
height hold) are the firmware's in both runs, so only the attitude controller differs. The kicks are SITL's built-in
disturbances (SIM_SHOVE_* = a push in m/s^2, SIM_TWIST_* = a spin in rad/s^2, both in the drone's own axes):
  push        hit squarely on the left side        3 m/s to the right                       SHOVE_Y
  flick       hit up under the left arms           rolls right at 230 deg/s                 TWIST_X
  arm tip     hit on the side of the front-left    pushed right + yawed at 260 deg/s        SHOVE_Y + TWIST_Z
  hard kick   a hard kick on the left arm tip       4.5 m/s right + rolls right at 860 deg/s SHOVE_Y + TWIST_X
              (about what a 0.5 kg foot at 2.5 m/s gives 0.16 m from the centre: 0.2 N m s)
Writes sim/logs/kick_test.csv (every sample of every kick), kick_test.txt (the numbers) and kick_test.png.
"""
import argparse
import csv
import math
import pathlib
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from athir_real_test import CENTER, LOGS, Drone, L  # noqa: E402

ALT = 15.0              # m, hover height (fence at 40 m)
BEFORE, AFTER = 1.0, 10.0   # s of data kept around each kick
AUX_CC = 109
PWM_LO, PWM_HI = 1155, 1945  # MOT_SPIN_MIN 0.15 / MOT_SPIN_MAX 0.95 on 1000-2000

KICKS = [
    dict(key="push", title="Push from the left side", what="3 m/s sideways",
         shove=(0, 20, 0, 150), twist=(0, 0, 0, 0), axis=None),
    dict(key="flick", title="Flick up under the left arms", what="rolls right at 230°/s",
         shove=(0, 0, 0, 0), twist=(40, 0, 0, 100), axis=0),
    # plotted as the heading change: the firmware keeps its yaw target within 45 deg of the drone, so the error from
    # the target flat-tops at 45 deg for both, while the heading shows how far each was turned and how much it lost
    dict(key="armtip", title="Kick on the side of an arm tip", what="3 m/s sideways + yaws at 260°/s",
         shove=(0, 20, 0, 150), twist=(0, 0, 30, 150), axis=2, plot="heading"),
    dict(key="hard", title="Hard kick on the left arm tip", what="4.5 m/s sideways + rolls right at 860°/s",
         shove=(0, 30, 0, 150), twist=(150, 0, 0, 100), axis=0),
]
CTRL = (("stock", "Stock PID"), ("ours", "Ours (geometric + L1)"))


def ckey(name):
    """Controller key: "ours", "ours_<variant>" or "stock". Logs written before 24 Dec 2026 used another name for
    the stock controller, so every name that is not one of ours counts as stock."""
    return name if name.startswith("ours") else "stock"


def quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2),
                              math.cos(y / 2), math.sin(y / 2))
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def angle_between(q0, q):
    """Rotation angle (deg) from attitude q0 to attitude q."""
    dot = abs(sum(a * b for a, b in zip(q0, q)))
    return math.degrees(2 * math.acos(min(1.0, dot)))


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


class KickDrone(Drone):
    def __init__(self, url):
        super().__init__(url)
        self.tb = 0.0                       # newest autopilot time (s since boot)
        self.att, self.pos, self.mot, self.pgc, self.pid, self.backs = [], [], [], [], [], []
        self.tgt = []                       # ATTITUDE_TARGET: (t, q) the attitude both controllers are told to hold

    def handle(self, msg):
        super().handle(msg)
        if msg.get_srcSystem() != self.m.target_system:
            return
        typ = msg.get_type()
        if typ == "ATTITUDE":
            self.tb = msg.time_boot_ms / 1000.0
            self.att.append((self.tb, msg.roll, msg.pitch, msg.yaw, msg.rollspeed, msg.pitchspeed, msg.yawspeed))
        elif typ == "ATTITUDE_TARGET":
            self.tgt.append((msg.time_boot_ms / 1000.0, tuple(msg.q)))
        elif typ == "LOCAL_POSITION_NED":
            self.pos.append((msg.time_boot_ms / 1000.0, msg.x, msg.y, msg.z, msg.vx, msg.vy))
        elif typ == "SERVO_OUTPUT_RAW":
            self.mot.append((msg.time_usec / 1e6, msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw))
        elif typ == "DEBUG_FLOAT_ARRAY" and str(msg.name).rstrip("\x00") == "PGC" and msg.array_id == 1:
            d = list(msg.data)
            self.pgc.append((msg.time_usec / 1e6, *d[:58]))
        elif typ == "PID_TUNING":           # the stock rate PID terms (GCS_PID_MASK), axis 1 roll 2 pitch 3 yaw
            self.pid.append((self.tb, msg.axis, msg.desired, msg.achieved, msg.FF, msg.P, msg.I, msg.D))
        elif typ == "STATUSTEXT" and "back to stock" in msg.text:
            self.backs.append(self.tb)

    def pump_sim(self, seconds, wall_max=120.0):
        """Pump until the autopilot's own clock has moved on by `seconds` (works at any SITL speed-up)."""
        target, end = self.tb + seconds, time.time() + wall_max
        while self.tb < target and time.time() < end:
            self.pump(0.02)

    def aux_cc(self, on):
        t_switch = self.tb
        if not self.command(L.MAV_CMD_DO_AUX_FUNCTION, AUX_CC, 2 if on else 0):
            raise RuntimeError("aux 109 refused")
        self.pump_sim(1.5)
        live = any(r[0] > t_switch + 0.5 for r in self.pgc)
        if live != on:
            raise RuntimeError(f"our controller should be {'on' if on else 'off'} but its frames say otherwise")

    def settle(self, minimum=6.0, timeout=30.0):
        self.pump_sim(minimum)
        end = self.tb + timeout
        while self.tb < end:
            a, p = self.att[-1], self.pos[-1]
            tilt = math.degrees(math.acos(math.cos(a[1]) * math.cos(a[2])))
            rate = math.degrees(max(abs(a[4]), abs(a[5]), abs(a[6])))
            if tilt < 2 and rate < 5 and math.hypot(p[4], p[5]) < 0.15:
                return True
            self.pump_sim(0.5)
        a = self.att[-1]
        self.event(f"did not settle in {minimum + timeout:.0f} s: roll {math.degrees(a[1]):.1f} pitch "
                   f"{math.degrees(a[2]):.1f} deg, rates {math.degrees(a[4]):.0f}/{math.degrees(a[5]):.0f}/"
                   f"{math.degrees(a[6]):.0f} deg/s")
        return False

    def kick(self, k):
        for axis, v in zip("XYZ", k["shove"][:3]):
            self.set_param(f"SIM_SHOVE_{axis}", v)
        for axis, v in zip("XYZ", k["twist"][:3]):
            self.set_param(f"SIM_TWIST_{axis}", v)
        self.pump_sim(0.3)
        tk = self.tb
        # both at once: no waiting for the echo between them
        for name, ms in (("SIM_SHOVE_TIME", k["shove"][3]), ("SIM_TWIST_TIME", k["twist"][3])):
            if ms:
                self.m.mav.param_set_send(self.m.target_system, 1, name.encode(), float(ms), L.MAV_PARAM_TYPE_REAL32)
        self.pump_sim(AFTER + 0.3)
        for p in ("SHOVE", "TWIST"):
            self.set_param(f"SIM_{p}_TIME", 0)
            for axis in "XYZ":
                self.set_param(f"SIM_{p}_{axis}", 0)
        return tk


def window(rows, tk):
    return [r for r in rows if tk - BEFORE <= r[0] <= tk + AFTER]


def analyse(d, k, tk):
    att, pos, mot, tgt = window(d.att, tk), window(d.pos, tk), window(d.mot, tk), window(d.tgt, tk)
    pre = [r for r in att if r[0] < tk]
    r0 = sum(r[1] for r in pre) / len(pre)
    p0 = sum(r[2] for r in pre) / len(pre)
    y0 = math.atan2(sum(math.sin(r[3]) for r in pre), sum(math.cos(r[3]) for r in pre))
    q0 = quat(r0, p0, y0)
    series = []                      # t from kick, attitude error, roll, yaw change, sideways, distance, height lost
    prep = [r for r in pos if r[0] < tk]
    x0 = sum(r[1] for r in prep) / len(prep)
    e0 = sum(r[2] for r in prep) / len(prep)
    z0 = sum(r[3] for r in prep) / len(prep)
    right = (-math.sin(y0), math.cos(y0))
    pi = ti = 0
    for r in att:
        while pi + 1 < len(pos) and pos[pi + 1][0] <= r[0]:
            pi += 1
        while ti + 1 < len(tgt) and tgt[ti + 1][0] <= r[0]:
            ti += 1
        p = pos[pi]
        q = quat(r[1], r[2], r[3])
        track = angle_between(tgt[ti][1], q) if tgt else float("nan")
        dx, de = p[1] - x0, p[2] - e0
        series.append((r[0] - tk, angle_between(q0, quat(r[1], r[2], r[3])),
                       math.degrees(r[1] - r0), wrap180(math.degrees(r[3] - y0)),
                       dx * right[0] + de * right[1], math.hypot(dx, de), p[3] - z0,
                       math.degrees(r[4]), math.degrees(r[6]), track))
    post = [s for s in series if s[0] >= 0]
    m = {}
    m["knocked_deg"] = max(s[9] for s in post)             # worst error from the attitude it is told to hold
    out2 = [s for s in post if s[9] > 2.0]
    m["track_2deg_s"] = out2[-1][0] if out2 else 0.0
    first3 = [s[9] for s in post if s[0] <= 3.0]
    m["track_rms_3s"] = math.sqrt(sum(v * v for v in first3) / len(first3))
    m["heading_end_deg"] = post[-1][3]
    m["worst_deg"] = max(s[1] for s in post)
    out = [s for s in post if s[1] > 2.0]
    m["settle_s"] = out[-1][0] if out else 0.0
    if k["axis"] is not None:
        col = 2 if k["axis"] == 0 else 3
        sgn = 1.0 if (k["twist"][k["axis"]] > 0) else -1.0
        peak = max(post, key=lambda s: sgn * s[col])
        m["axis_peak_deg"] = sgn * peak[col]
        m["swing_back_deg"] = max(0.0, max(-sgn * s[col] for s in post if s[0] >= peak[0]))
        rc = 7 if k["axis"] == 0 else 8
        m["peak_rate_dps"] = max(abs(s[rc]) for s in post)
    m["pushed_m"] = max(s[5] for s in post)
    far = [s for s in post if s[5] > 0.5]
    m["back_05m_s"] = far[-1][0] if far else 0.0
    m["end_off_m"] = post[-1][5]
    m["height_lost_m"] = max(0.0, max(s[6] for s in post))      # NED z: + is down
    postm = [r for r in mot if r[0] >= tk]
    if len(postm) > 1:
        dt = (postm[-1][0] - postm[0][0]) / (len(postm) - 1)
        m["motor_limit_s"] = dt * sum(1 for r in postm if max(r[1:5]) >= PWM_HI or min(r[1:5]) <= PWM_LO)
    else:
        m["motor_limit_s"] = float("nan")
    m["handbacks"] = sum(1 for t in d.backs if tk <= t <= tk + AFTER)
    return series, m


def plot(results, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    surface, ink, muted, grid = "#ecebe8", "#1d1d1b", "#5f5e5a", "#d3d1cb"
    colour = {"stock": "#2a78d6", "ours": "#eb6834"}
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "text.color": ink,
                         "axes.labelcolor": muted, "xtick.color": muted, "ytick.color": muted,
                         "axes.edgecolor": grid})
    fig, axes = plt.subplots(len(KICKS), 2, figsize=(11.5, 2.75 * len(KICKS) + 0.9), facecolor=surface,
                             gridspec_kw=dict(width_ratios=[1, 1]))
    for i, k in enumerate(KICKS):
        a1, a2 = axes[i]
        for ax in (a1, a2):
            ax.set_facecolor(surface)
            ax.grid(color=grid, lw=0.6)
            ax.axvline(0, color=muted, lw=0.8, ls=(0, (2, 2)))
            for s in ("top", "right"):
                ax.spines[s].set_visible(False)
        heading = k.get("plot") == "heading"
        col = 3 if heading else 9
        a1.axhspan(-2 if heading else 0, 2, color=grid, alpha=0.6, lw=0)
        off = {"stock": (6, 5), "ours": (6, -11)}
        for c, name in CTRL:
            r = results.get((k["key"], c))
            if r is None:
                continue
            s, m = r
            t = [v[0] for v in s]
            a1.plot(t, [v[col] for v in s], color=colour[c], lw=1.6, label=name)
            a2.plot(t, [v[5] for v in s], color=colour[c], lw=1.6, label=name)
            pk = max(s, key=lambda v: v[col])
            a1.plot(pk[0], pk[col], "o", ms=5, color=colour[c], mec=surface, mew=1.2)
            a1.annotate(f"{pk[col]:.1f}°", (pk[0], pk[col]), xytext=off[c], textcoords="offset points",
                        fontsize=8.5, color=ink)
            if heading:                     # where it ended up: the heading it lost for good
                a1.annotate(f"{s[-1][col]:+.0f}° at the end", (s[-1][0], s[-1][col]), xytext=(-4, 5 if c == "stock" else -12),
                            textcoords="offset points", fontsize=8, color=ink, ha="right")
            pd = max(s, key=lambda v: v[5])
            a2.plot(pd[0], pd[5], "o", ms=5, color=colour[c], mec=surface, mew=1.2)
            dist = f"{pd[5] * 100:.0f} cm" if pd[5] < 0.2 else f"{pd[5]:.1f} m"
            a2.annotate(dist, (pd[0], pd[5]), xytext=off[c], textcoords="offset points", fontsize=8.5, color=ink)
            if k["key"] == "hard":
                a2.annotate(f"{s[-1][5]:.2f} m after 10 s", (s[-1][0], s[-1][5]), xytext=(-4, 5),
                            textcoords="offset points", fontsize=8, color=ink, ha="right")
        a1.set_xlim(-0.5, AFTER if heading else 6)
        a2.set_xlim(-0.5, AFTER)
        if not heading:
            a1.set_ylim(bottom=0)
        a2.set_ylim(bottom=0)
        a1.set_title(f"{i + 1}  {k['title']}  ({k['what']})", loc="left", fontsize=10, color=ink, pad=6)
        a1.set_ylabel("heading turned by\nthe kick (°)" if heading else "off the attitude it is\ntold to hold (°)")
        a2.set_ylabel("distance from its\nhover spot (m)")
        if i == len(KICKS) - 1:
            a1.set_xlabel("seconds after the kick")
            a2.set_xlabel("seconds after the kick")
    h, lab = axes[0][0].get_legend_handles_labels()
    fig.legend(h, lab, loc="upper right", ncol=2, frameon=False, fontsize=9.5, bbox_to_anchor=(0.985, 0.995))
    fig.suptitle("ATHIR kicked while hovering in Loiter (SITL copy of the real drone, 1.55 kg)", x=0.012,
                 ha="left", y=0.99, fontsize=11.5, color=ink, fontweight="bold")
    fig.text(0.012, 0.962, "Grey band = within 2°.  Same kicks, same position and height hold, same stiffness and "
             "damping gains (the stock ones); only the attitude controller's structure differs.", fontsize=8.5,
             color=muted)
    fig.tight_layout(rect=(0, 0, 1, 0.955))
    fig.savefig(path, dpi=130, facecolor=surface)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="tcp:127.0.0.1:5760")
    ap.add_argument("--only", default="", help="comma list of kicks, e.g. push,hard (default all)")
    ap.add_argument("--ctrl", default="stock,ours", help="controllers to kick (default both)")
    ap.add_argument("--variant", action="append", default=[],
                    help="extra version of ours, NAME:PARAM=V,PARAM=V (e.g. fast:CC3_L1_W1=40,CC3_L1_W2=40); "
                         "its parameters are set before each of its kicks and put back after")
    ap.add_argument("--tag", default="", help="suffix for the output files, e.g. _diag")
    ap.add_argument("--replot", action="store_true", help="only redraw kick_test<tag>.png from its .csv (no flight)")
    ap.add_argument("--stream-hz", type=float, default=50.0,
                    help="ATTITUDE / ATTITUDE_TARGET / SERVO_OUTPUT_RAW rate (position at half); 200 for the video")
    args = ap.parse_args()
    if args.replot:
        results = {}
        with open(LOGS / f"kick_test{args.tag}.csv", newline="") as f:
            for row in csv.DictReader(f):
                key = (row["kick"], ckey(row["controller"]))
                results.setdefault(key, ([], {}))[0].append(tuple(float(row[c]) for c in list(row)[2:]))
        plot(results, LOGS / f"kick_test{args.tag}.png")
        return
    kicks = [k for k in KICKS if not args.only or k["key"] in args.only.split(",")]
    ctrls = [c for c in CTRL if c[0] in [ckey(x) for x in args.ctrl.split(",")]]
    variants = {}
    for v in args.variant:
        name, _, plist = v.partition(":")
        variants["ours_" + name] = {a: float(b) for a, b in (x.split("=") for x in plist.split(",") if x)}
        ctrls.append(("ours_" + name, f"Ours ({name}: {plist})"))
    defaults = {}
    out = lambda ext: LOGS / f"kick_test{args.tag}{ext}"
    kick_t = {}
    d = KickDrone(args.url)
    results, lines, ok = {}, [], True
    try:
        d.ready()
        cc = d.get_param("CC_TYPE")
        if cc != 3:
            raise RuntimeError(f"CC_TYPE is {cc}, not 3: was kick_test.parm loaded?")
        d.set_param("CC3_VIZ_HZ", 50)
        d.set_param("GCS_PID_MASK", 7)
        for pv in variants.values():
            for pname in pv:
                if pname not in defaults:
                    defaults[pname] = d.get_param(pname)
        lines.append(f"CC_TYPE 3, CC3_MAXERR {d.get_param('CC3_MAXERR'):.0f} deg, CC3_L1_EN "
                     f"{d.get_param('CC3_L1_EN'):.0f}, CC3_RP_WN {d.get_param('CC3_RP_WN'):.0f} (= stock stiffness), "
                     f"CC3_IXX {d.get_param('CC3_IXX'):.4f} (plant 0.0134)")
        hz_a = args.stream_hz
        for mid, hz in ((L.MAVLINK_MSG_ID_ATTITUDE, hz_a), (L.MAVLINK_MSG_ID_LOCAL_POSITION_NED, hz_a / 2),
                        (L.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, hz_a), (L.MAVLINK_MSG_ID_PID_TUNING, 50),
                        (L.MAVLINK_MSG_ID_ATTITUDE_TARGET, hz_a)):
            d.command(L.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 1e6 / hz, wait=False)
        d.test = "takeoff"
        d.takeoff_althold(ALT)
        d.mode("LOITER")
        d.aux_cc(False)
        d.settle(8)
        for k in kicks:
            for c, name in ctrls:
                d.test = f"{k['key']}/{c}"
                for pname, pval in defaults.items():
                    d.set_param(pname, variants.get(c, {}).get(pname, pval))
                d.aux_cc(c != "stock")
                settled = d.settle()
                print(f"  kick '{k['key']}' with {name}")
                tk = d.kick(k)
                kick_t[(k["key"], c)] = tk
                results[(k["key"], c)] = analyse(d, k, tk)
                results[(k["key"], c)][1]["settled_before"] = int(settled)
                if d.m.flightmode != "LOITER" or not d.armed:
                    raise RuntimeError(f"after the kick: mode {d.m.flightmode}, armed {d.armed}")
                if c != "stock" and results[(k["key"], c)][1]["handbacks"]:
                    d.event("our controller handed back to stock during this kick")
        d.test = "land"
        d.aux_cc(False)
        d.land_and_wait()
    except Exception as e:
        ok = False
        lines.append(f"STOPPED: {e}")
        print("ERROR", e)
        try:
            d.land_and_wait(90)
        except Exception:
            pass

    keys = ["knocked_deg", "track_2deg_s", "track_rms_3s", "heading_end_deg", "worst_deg", "settle_s", "axis_peak_deg", "swing_back_deg", "peak_rate_dps", "pushed_m",
            "back_05m_s", "end_off_m", "height_lost_m", "motor_limit_s", "handbacks", "settled_before"]
    with open(out(".csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kick", "controller", "t_s", "att_change_deg", "roll_deg", "yaw_change_deg", "sideways_m",
                    "distance_m", "down_m", "roll_rate_dps", "yaw_rate_dps", "track_err_deg"])
        for (kk, c), (s, _) in results.items():
            for v in s:
                w.writerow([kk, c] + [round(x, 4) for x in v])
    # the terms of each controller around each kick: ours from its PGC frames, the stock controller's from PID_TUNING
    with open(out("_terms.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kick", "controller", "t_s", "axis", "a", "b", "c", "d", "e", "f", "g", "h"])
        names = {"ours": "a..h = stiffness, damping, integral, feedforward, L1, total (N m), mixer cmd, flags",
                 "stock": "a..h = desired, achieved (deg/s), FF, P, I, D, -, -"}
        for (kk, c), tk in kick_t.items():
            if c != "stock":
                for r in window(d.pgc, tk):
                    for ax in range(3):
                        w.writerow([kk, c, round(r[0] - tk, 4), ax] + [round(r[1 + j + ax], 5)
                                   for j in (6, 9, 12, 15, 18, 21, 24)] + [int(r[1 + 28])])
            else:
                for r in window(d.pid, tk):
                    w.writerow([kk, c, round(r[0] - tk, 4), r[1] - 1] + [round(x, 5) for x in r[2:]] + [0, 0])
        w.writerow([names["ours"]])
        w.writerow([names["stock"]])
    # the raw pose around each kick, for the kick film (sim/tests/kick_film_data.py): NED, rad, m, PWM
    with open(out("_pose.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kick", "controller", "src", "t_s", "v1", "v2", "v3", "v4", "v5", "v6"])
        for (kk, c), tk in kick_t.items():
            for src, rows, n in (("att", d.att, 6), ("pos", d.pos, 5), ("mot", d.mot, 4)):
                for r in window(rows, tk):
                    w.writerow([kk, c, src, round(r[0] - tk, 5)] + [round(x, 6) for x in r[1:1 + n]])
            for r in window(d.tgt, tk):
                w.writerow([kk, c, "tgt", round(r[0] - tk, 5)] + [round(x, 6) for x in r[1]])
        w.writerow(["# att: roll pitch yaw p q r (rad, rad/s); pos: x y z vx vy (NED m, m/s); mot: PWM 1-4; "
                    "tgt: q w x y z (ATTITUDE_TARGET)"])
    lines.append("")
    lines.append("columns: " + ", ".join(keys))
    for k in kicks:
        for c, _ in ctrls:
            r = results.get((k["key"], c))
            if r is None:
                continue
            m = r[1]
            f = [f"{m.get(x, float('nan')):.2f}" if isinstance(m.get(x, float('nan')), float) else str(m.get(x))
                 for x in keys]
            lines.append(f"{k['key']:<10} {c:<14}  " + "  ".join(f"{v:>6}" for v in f))
    lines.append("")
    lines += [f"  {e[0]:7.1f}s [{e[1]}] {e[2]} {e[3]}" for e in d.events if "PreArm" not in e[3]]
    out(".txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    try:
        plot(results, out(".png"))
    except Exception as e:
        print("plot skipped:", e)
    sys.exit(0 if ok and len(results) == len(ctrls) * len(kicks) else 1)


if __name__ == "__main__":
    main()
