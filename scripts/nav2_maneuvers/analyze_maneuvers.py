#!/usr/bin/env python3
"""Analyse a run_maneuvers.py session: per run and per configuration x maneuver.

Per run (from its bag; base_link pose = /rover/pose):
  start_dyaw   the rover's heading at the start vs the intended start heading (deg)
  turned       heading change start -> end vs the maneuver's (deg; U-turn 180, 90-turn 90, lane 0)
  time, path   duration (s) and driven length (m) until the goal was reached / the run was cancelled
  gears        gear changes (applied forward <-> reverse, cmd_vel_out)
  replans      how often the plan's shape changed (first move's gear flipped or its end moved > 0.3 m)
  dev_first    mean / max distance of the driven path from the FIRST plan (m)
  dev_cur      mean distance from the plan as it was 2 s earlier (m)
  start_dpos   distance of the actual start from the intended start position (m)
  wz_max       largest applied |wz| (rad/s); hi_wz: share of the driving time with |wz| > 0.63
  end          remaining distance (m) / heading error (deg) at the end, outcome

    /usr/bin/python3 scripts/nav2_maneuvers/analyze_maneuvers.py SESSION_DIR
Writes SESSION_DIR/analysis.csv.
"""
import csv
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

MANEUVER_DTH = {"uturn": 180.0, "turn90": 90.0, "lane": 0.0, "uturn_t": 180.0, "turn90_t": 90.0}
STARTS = {"L": (-1.5, -0.3, 0.0), "R": (-1.5, 0.7, 0.0)}   # round 1 (round 2 logs start_x/y/yaw)


def yaw_of(o):
    return math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=""), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in ("/rover/pose", "/plan", "/roseybot_base_controller/cmd_vel_out")
                                                  if t in types]))
    P, plans, O = [], [], []
    while r.has_next():
        tp, raw, ts = r.read_next()
        m = deserialize_message(raw, get_message(types[tp]))
        t = ts * 1e-9
        if tp == "/rover/pose":
            P.append((t, m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)))
        elif tp == "/plan" and m.poses:
            plans.append((t, np.array([(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation)) for p in m.poses])))
        elif tp.endswith("cmd_vel_out"):
            O.append((t, m.twist.linear.x, m.twist.angular.z))
    P = np.array(P) if P else np.zeros((0, 4))
    if len(P):
        P = P[np.argsort(P[:, 0])]
        P[:, 3] = np.unwrap(P[:, 3])
    return P, plans, np.array(O) if O else np.zeros((0, 3))


def dist_to_poly(pts, poly):
    a, b = poly[:-1, :2], poly[1:, :2]
    ab = b - a
    L2 = np.maximum((ab ** 2).sum(1), 1e-12)
    out = np.empty(len(pts))
    for i, p in enumerate(pts):
        u = np.clip(((p - a) * ab).sum(1) / L2, 0, 1)
        out[i] = np.hypot(*(a + u[:, None] * ab - p).T).min()
    return out


def first_gear(plan):
    if len(plan) < 3:
        return 0
    d = plan[min(5, len(plan) - 1), :2] - plan[0, :2]
    return int(np.sign(d[0] * math.cos(plan[0, 2]) + d[1] * math.sin(plan[0, 2])))


def analyse_run(row, bag):
    P, plans, O = read(bag)
    t0 = float(row["t_start"])
    t1 = t0 + float(row["seconds"])
    out = dict(row)
    P = P[(P[:, 0] >= t0) & (P[:, 0] <= t1 + 0.5)]
    if len(P) < 20:
        out["note"] = "no pose data"
        return out
    # intended start: round 2 logs the actual start the goal was set from; round 1 the fixed STARTS
    sx, sy, syaw = ((float(row["start_x"]), float(row["start_y"]), float(row["start_yaw"])) if row.get("start_yaw")
                    else STARTS[row["side"]])
    out["start_dyaw"] = math.degrees(math.remainder(P[0, 3] - syaw, math.tau))
    out["start_dpos"] = math.hypot(P[0, 1] - sx, P[0, 2] - sy)
    sgn = 1.0 if row["side"] == "L" else -1.0
    out["turned"] = sgn * math.degrees(P[-1, 3] - P[0, 3])
    out["turn_needed"] = MANEUVER_DTH[row["maneuver"]]
    out["path"] = float(np.hypot(*np.diff(P[:, 1:3], axis=0).T).sum())
    o = O[(O[:, 0] >= t0) & (O[:, 0] <= t1)]
    mv = o[np.abs(o[:, 1]) > 0.03]
    out["gears"] = int((np.diff(np.sign(mv[:, 1])) != 0).sum()) if len(mv) > 1 else 0
    out["wz_max"] = float(np.abs(o[:, 2]).max()) if len(o) else np.nan
    drive = (np.abs(o[:, 1]) > 0.02) | (np.abs(o[:, 2]) > 0.02)
    out["hi_wz"] = float((np.abs(o[drive, 2]) > 0.635).mean()) if drive.any() else np.nan
    pl = [(t, p) for t, p in plans if t0 - 0.5 <= t <= t1 and len(p) >= 2]
    if pl:
        d1 = dist_to_poly(P[::10, 1:3], pl[0][1])
        out["dev_first_mean"], out["dev_first_max"] = float(d1.mean()), float(d1.max())
        # vs the plan as it was 2 s earlier (a plan made every second always starts at the rover)
        cur = []
        for t, x, y, _ in P[::10]:
            old = [k for k, (tp, _) in enumerate(pl) if tp <= t - 2.0]
            if old:
                cur.append(dist_to_poly(np.array([[x, y]]), pl[old[-1]][1])[0])
        out["dev_cur_mean"] = float(np.mean(cur)) if cur else np.nan
        changes = 0
        for (_, a), (_, b) in zip(pl, pl[1:]):
            if first_gear(a) != first_gear(b) or np.hypot(*(a[-1, :2] - b[-1, :2])) > 0.3:
                changes += 1
        out["replans"] = changes
        out["n_plans"] = len(pl)
    return out


def main():
    d = Path(sys.argv[1]).expanduser()
    rows = list(csv.DictReader(open(d / "runs.csv")))
    res = []
    for r in rows:
        bag = d / "runs" / r["bag"]
        if not (bag / "metadata.yaml").exists():
            continue
        res.append(analyse_run(r, bag))
    keys = ["idx", "config", "maneuver", "side", "outcome", "seconds", "path", "gears", "replans", "n_plans",
            "dev_first_mean", "dev_first_max", "dev_cur_mean", "wz_max", "hi_wz", "start_dpos", "start_dyaw", "turned",
            "turn_needed", "pos_err", "yaw_err_deg"]
    with open(d / "analysis.csv", "w", newline="") as f:
        w = csv.DictWriter(f, keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(res)

    def f(x, fmt="{:.2f}"):
        try:
            return fmt.format(float(x))
        except (TypeError, ValueError):
            return "-"
    print(f"{'#':>3} cfg {'man':6s} s {'outcome':11s} {'time':>5} {'path':>5} {'gear':>4} {'repl':>4} "
          f"{'devF':>5} {'devC':>5} {'wzmax':>5} {'hiwz':>4} {'st m':>4} {'start':>6} {'turned':>6}/{'need':<4} {'end m':>5} {'end°':>5}")
    for r in res:
        print(f"{r['idx']:>3} {r['config']:>3} {r['maneuver']:6s} {r['side']} {r['outcome']:11s} {f(r['seconds'], '{:5.0f}')} "
              f"{f(r.get('path'), '{:5.1f}')} {f(r.get('gears'), '{:4.0f}')} {f(r.get('replans'), '{:4.0f}')} "
              f"{f(r.get('dev_first_mean'), '{:5.2f}')} {f(r.get('dev_cur_mean'), '{:5.2f}')} {f(r.get('wz_max'), '{:5.2f}')} "
              f"{f(r.get('hi_wz'), '{:4.2f}')} {f(r.get('start_dpos'), '{:4.2f}')} {f(r.get('start_dyaw'), '{:+6.0f}')} {f(r.get('turned'), '{:+6.0f}')}/"
              f"{f(r.get('turn_needed'), '{:<4.0f}')} {f(r['pos_err'], '{:5.2f}')} {f(r['yaw_err_deg'], '{:5.0f}')}")

    print("\nper configuration (mean over all its runs; reached = within the goal tolerance):")
    groups = defaultdict(list)
    for r in res:
        groups[r["config"]].append(r)
    for c in sorted(groups):
        g = groups[c]
        m = lambda k: np.nanmean([float(x[k]) if x.get(k) not in (None, "") else np.nan for x in g])
        print(f"  {c}: n {len(g):2d}, reached {sum(x['outcome'] == 'reached' for x in g):2d}, time {m('seconds'):5.1f} s, "
              f"path {m('path'):4.1f} m, gears {m('gears'):.1f}, replans {m('replans'):.1f}, dev first plan "
              f"{m('dev_first_mean'):.2f} m, dev current plan {m('dev_cur_mean'):.2f} m, wz max {m('wz_max'):.2f}, "
              f"|start heading off| {np.nanmean([abs(float(x['start_dyaw'])) for x in g if 'start_dyaw' in x]):.0f} deg")
    print("\nper configuration x maneuver (time s / gears / dev current plan m / reached):")
    for man in MANEUVER_DTH:
        line = f"  {man:6s}"
        for c in sorted(groups):
            g = [x for x in groups[c] if x["maneuver"] == man]
            if g:
                line += (f" | {c}: {np.mean([float(x['seconds']) for x in g]):4.0f} / "
                         f"{np.mean([float(x.get('gears', np.nan)) for x in g]):3.1f} / "
                         f"{np.nanmean([float(x.get('dev_cur_mean', np.nan)) for x in g]):.2f} / "
                         f"{sum(x['outcome'] == 'reached' for x in g)}/{len(g)}")
        print(line)
    print(f"\n-> {d / 'analysis.csv'}")


if __name__ == "__main__":
    main()
