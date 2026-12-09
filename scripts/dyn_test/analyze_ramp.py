#!/usr/bin/env python3
"""Compare dyn_command_test sessions run with different angular ramps on the Pi's base controller
(angular.z.max_acceleration; 12/09: 0.21 vs 0.4 rad/s^2): how fast a turn really starts, and what
it costs the motors.

Per command (from rest):
  ramp_az     the applied ramp measured in cmd_vel_out (rad/s^2) -- checks the setting took effect
  t90 cmd     time until cmd_vel_out's wz is at 90 % of the command
  t90 yaw     time until the real yaw rate (OptiTrack, 0.3 s fit) is at 90 % of its steady value
  head@0.5/1  heading change (deg) after 0.5 m / 1.0 m driven
  r, gain     steady turn radius (m) and yaw gain (measured / commanded yaw rate), as analyze_dyn_test
  I max       peak wheel current (A); dropout: a motor's PWM at 0 (CHECK_VELOCITY fault)
Commands appearing in several sessions are grouped by command and measured ramp.

    /usr/bin/python3 scripts/dyn_test/analyze_ramp.py SESSION_DIR [SESSION_DIR ...] [--skip DIR:IDX,IDX]
"""
import argparse
import collections
import csv
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

WHEELS = ["BL", "FL", "FR", "BR"]


def ypr_yaw(o):
    return math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))


def read(folder: Path):
    bags = sorted(p for p in folder.iterdir() if p.name.startswith("bag") and (p / "metadata.yaml").exists())
    P, O, J = [], [], []
    for b in bags:
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=str(b), storage_id=""), rosbag2_py.ConverterOptions("", ""))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        r.set_filter(rosbag2_py.StorageFilter(
            topics=["/rover/pose", "/roseybot_base_controller/cmd_vel_out", "/dynamic_joint_states"]))
        while r.has_next():
            tp, raw, t = r.read_next()
            m = deserialize_message(raw, get_message(types[tp]))
            if tp == "/rover/pose":
                P.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.position.x,
                          m.pose.position.y, ypr_yaw(m.pose.orientation)))
            elif tp.endswith("cmd_vel_out"):
                O.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.twist.linear.x, m.twist.angular.z))
            else:
                d = [dict(zip(iv.interface_names, iv.values)) for iv in m.interface_values]
                J.append([t * 1e-9] + [x["velocity"] for x in d] + [x["pwm"] for x in d] + [x["current"] for x in d])
    P = np.array(P)
    P = P[np.argsort(P[:, 0])]
    P[:, 3] = np.unwrap(P[:, 3])
    O = np.array(O)
    O = O[np.argsort(O[:, 0])]
    return P, O, (np.array(J) if J else np.zeros((0, 13)))   # rover_sim has no wheel states


def analyse(folder: Path, skip):
    P, O, J = read(folder)
    out = []
    for c in csv.DictReader(open(folder / "commands.csv")):
        idx = int(c["idx"])
        if idx in skip:
            continue
        t0, vx, wz, held = float(c["t_start"]), float(c["vx"]), float(c["wz"]), float(c["held_s"])
        r = dict(session=folder.name, idx=idx, vx=vx, wz=wz, held=held)
        o = O[(O[:, 0] >= t0 - 0.2) & (O[:, 0] <= t0 + held)]
        # measured ramp: wz slope while it climbs (between 10 % and 80 % of the command)
        frac = o[:, 2] / wz
        cl = (frac > 0.1) & (frac < 0.8)
        r["ramp_az"] = abs(np.polyfit(o[cl, 0], o[cl, 2], 1)[0]) if cl.sum() >= 3 else np.nan
        at = o[frac >= 0.9]
        r["t90_cmd"] = (at[0, 0] - t0) if len(at) else np.nan
        full = o[frac >= 0.98]
        t_full = (full[0, 0] - t0) if len(full) else np.nan
        # motor dropout: any PWM exactly 0 for > 0.2 s after 0.5 s
        j = J[(J[:, 0] >= t0 + 0.5) & (J[:, 0] <= t0 + held)]
        off = (np.abs(j[:, 5:9]) < 1e-6).any(1)
        drop, dropped = held, ""
        for k in np.flatnonzero(off):
            nxt = j[(j[:, 0] >= j[k, 0]) & (j[:, 0] <= j[k, 0] + 0.2)]
            if len(nxt) >= 2 and (np.abs(nxt[:, 5:9]) < 1e-6).any(1).all():
                drop = j[k, 0] - t0
                dropped = ",".join(w for w, p in zip(WHEELS, j[k, 5:9]) if abs(p) < 1e-6)
                break
        r["drop"], r["dropped"] = drop, dropped
        jj = J[(J[:, 0] >= t0) & (J[:, 0] <= t0 + held)]
        r["i_max"] = float(np.abs(jj[:, 9:13]).max()) if len(jj) else np.nan
        # real motion
        p = P[(P[:, 0] >= t0) & (P[:, 0] <= t0 + min(held, drop) + 0.05)]
        if len(p) < 60:
            out.append(r)
            continue
        tt = p[:, 0] - t0
        s = np.r_[0, np.cumsum(np.hypot(np.diff(p[:, 1]), np.diff(p[:, 2])))]
        for d in (0.5, 1.0):
            k = np.searchsorted(s, d)
            r[f"head{d}"] = math.degrees(abs(p[k, 3] - p[0, 3])) if k < len(p) else np.nan
        # yaw rate, 0.3 s sliding fit
        win = 0.3
        rate = np.full(len(p), np.nan)
        for i in range(len(p)):
            m = (tt >= tt[i] - win / 2) & (tt <= tt[i] + win / 2)
            if m.sum() >= 10:
                rate[i] = np.polyfit(tt[m], p[m, 3], 1)[0]
        if not np.isnan(t_full):
            st = (tt >= t_full + 0.3) & (tt <= min(held, drop))
            if st.sum() >= 60 and tt[st][-1] - tt[st][0] >= 0.8:
                w = np.polyfit(tt[st], p[st, 3], 1)[0]
                dxy = np.diff(p[st, 1:3], axis=0)
                v = np.sum(dxy[:, 0] * np.cos(p[st][:-1, 3]) + dxy[:, 1] * np.sin(p[st][:-1, 3])) / (tt[st][-1] - tt[st][0])
                r.update(w=w, v=v, gain=w / wz, r_real=abs(v / w) if abs(w) > 1e-3 else np.inf)
                hit = np.flatnonzero(np.abs(rate) >= 0.9 * abs(w))
                r["t90_yaw"] = tt[hit[0]] if len(hit) else np.nan
        out.append(r)
    return out


def fmt(x, f="{:.2f}"):
    return "  -  " if x is None or (isinstance(x, float) and np.isnan(x)) else f.format(x)


def dropout_text(r):
    return f"{r['drop']:.1f}s {r['dropped']}" if r["dropped"] else "-"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sessions", nargs="+", type=Path)
    ap.add_argument("--skip", action="append", default=[], help="DIR_NAME:IDX,IDX (commands to leave out)")
    a = ap.parse_args()
    skip = collections.defaultdict(set)
    for s in a.skip:
        name, ids = s.split(":")
        skip[name] |= {int(x) for x in ids.split(",")}
    rows = []
    for f in a.sessions:
        rows += analyse(f.expanduser(), skip[f.expanduser().name])
    print(f"{'session-#':>20s} {'cmd':>11s} | {'ramp':>5s} {'t90cmd':>6s} {'t90yaw':>6s} | {'h@0.5m':>6s} {'h@1m':>5s} | "
          f"{'r':>5s} {'gain':>5s} | {'I max':>5s} dropout")
    key = lambda r: (r["vx"] < 0, abs(r["vx"]), abs(r["wz"]), r["wz"] < 0, r.get("ramp_az", 0))
    for r in sorted(rows, key=key):
        print(f"{r['session'][-9:] + '-' + str(r['idx']):>20s} {r['vx']:+.2f},{r['wz']:+.2f} | {fmt(r['ramp_az'])} "
              f"{fmt(r['t90_cmd'], '{:5.1f}s')} {fmt(r.get('t90_yaw'), '{:5.1f}s')} | {fmt(r.get('head0.5'), '{:5.0f}')} "
              f"{fmt(r.get('head1.0'), '{:5.0f}')} | {fmt(r.get('r_real'))} {fmt(r.get('gain'))} | {fmt(r['i_max'], '{:5.1f}')} "
              f"{dropout_text(r)}")
    # summary per ramp setting (rounded measured ramp), over the commands present in every setting
    by = collections.defaultdict(dict)
    for r in rows:
        if np.isnan(r["ramp_az"]):
            continue
        by[round(r["ramp_az"] * 10) / 10][(r["vx"], r["wz"])] = by[round(r["ramp_az"] * 10) / 10].get((r["vx"], r["wz"]), []) + [r]
    if len(by) >= 2:
        common = set.intersection(*(set(d) for d in by.values()))
        print(f"\nper ramp setting, mean over the {len(common)} commands driven with every setting:")
        for ramp, d in sorted(by.items()):
            rs = [x for k in common for x in d[k]]
            m = lambda f: np.nanmean([x.get(f, np.nan) for x in rs])
            nd = sum(bool(x["dropped"]) for x in rs)
            print(f"  ramp ~{ramp:.1f} rad/s^2: t90 cmd {m('t90_cmd'):.1f} s, t90 yaw {m('t90_yaw'):.1f} s, heading after "
                  f"0.5 m {m('head0.5'):.0f} deg / 1 m {m('head1.0'):.0f} deg, steady r {m('r_real'):.2f} m, gain "
                  f"{m('gain'):.2f}, I max {m('i_max'):.1f} A, dropouts {nd}/{len(rs)}")


if __name__ == "__main__":
    main()
