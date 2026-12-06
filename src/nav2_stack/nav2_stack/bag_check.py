#!/usr/bin/env python3
"""Sanity check of a trial bag's OptiTrack pose (autonomous_trials pauses on a faulty one).

Flags a bag when (thresholds below):
  attitude  more than ATT_MAX_FRAC of the poses with |pitch| or |roll| > ATT_MAX_DEG
            (real slopes reach ~15 deg; 12/06 run 3: a flipped rigid body, 50-180 deg)
  missing   no /FitRosey_passive/pose, fewer than MIN_POSES poses, or a median rate < MIN_RATE_HZ
  jumps     more than MAX_JUMPS consecutive poses > JUMP_M apart within < GAP_S (marker swaps)
  gaps      more than MAX_GAP_FRAC of the driving time (moving cmd_vel_out) without OptiTrack:
            gaps > GAP_S or frozen (exactly repeated) poses, incl. a pose stream that starts late /
            stops early. Standing still doesn't count (rover_sim repeats poses then; retraining only
            uses moving commands). dynamics_retrain drops such samples anyway: this catches heavy loss

Also the live-pose check autonomous_trials runs before each trial (live_pose_problem).

Offline: python3 -m nav2_stack.bag_check BAG_OR_FOLDER ...   (ROS sourced)
"""
import math
import sys
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

POSE_TOPIC = "/FitRosey_passive/pose"
ATT_MAX_DEG = 25.0
ATT_MAX_FRAC = 0.01
MIN_POSES = 30
MIN_RATE_HZ = 60.0       # OptiTrack streams ~120 Hz
JUMP_M = 0.05            # the rover moves < 2 mm between 120 Hz poses
MAX_JUMPS = 3
GAP_S = 0.25             # = dynamics_retrain.MOCAP_GAP_S
MAX_GAP_FRAC = 0.10
CMD_TOPIC = "/roseybot_base_controller/cmd_vel_out"
STAT_VX = STAT_WZ = 0.02  # moving command, = dynamics_retrain.STAT_VX / STAT_WZ
CMD_HOLD_S = 0.5         # a command counts as current this long after it was published
GRID_S = 0.01
MIN_DRIVE_S = 1.0        # less driving than this: no gap verdict
LIVE_STALE_S = 2.0


def pitch_roll(qx, qy, qz, qw):
    """rad, same convention as autonomous_trials.PoseWatcher / dynamics_retrain."""
    pitch = np.arcsin(np.clip(2.0 * (qw * qy - qz * qx), -1.0, 1.0))
    roll = np.arctan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    return pitch, roll


def read_poses(bag: Path):
    """(P, C, span): P (N, 9) [t_recorded, x, y, z, qx, qy, qz, qw, t_header] of POSE_TOPIC (None
    without the topic), C (M, 3) [t_recorded, vx, wz] of CMD_TOPIC (None without it), and the bag's
    recorded (start, end) time."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from geometry_msgs.msg import PoseStamped, TwistStamped
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=""), rosbag2_py.ConverterOptions("", ""))
    meta = r.get_metadata()
    span = None
    try:   # Jazzy: rclpy Time / Duration (older: datetime / timedelta)
        st, du = meta.starting_time, meta.duration
        t0 = st.nanoseconds * 1e-9 if hasattr(st, "nanoseconds") else st.timestamp()
        span = (t0, t0 + (du.nanoseconds * 1e-9 if hasattr(du, "nanoseconds") else du.total_seconds()))
    except Exception:
        pass
    have = {t.name for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in (POSE_TOPIC, CMD_TOPIC) if t in have]))
    P, C = [], []
    while r.has_next():
        topic, raw, t_ns = r.read_next()
        if topic == POSE_TOPIC:
            m = deserialize_message(raw, PoseStamped)
            p, q = m.pose.position, m.pose.orientation
            P.append((t_ns * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                      m.header.stamp.sec + m.header.stamp.nanosec * 1e-9))
        else:
            m = deserialize_message(raw, TwistStamped)
            C.append((t_ns * 1e-9, m.twist.linear.x, m.twist.angular.z))
    P = (np.array(P) if P else np.zeros((0, 9))) if POSE_TOPIC in have else None
    C = (np.array(C) if C else np.zeros((0, 3))) if CMD_TOPIC in have else None
    return P, C, span


def driving_mask(grid: np.ndarray, C: Optional[np.ndarray]) -> np.ndarray:
    """True where the latest cmd_vel_out (within CMD_HOLD_S) is a moving command; everywhere
    without command data."""
    if C is None or len(C) == 0:
        return np.ones(len(grid), dtype=bool)
    C = C[np.argsort(C[:, 0], kind="stable")]
    k = np.searchsorted(C[:, 0], grid, side="right") - 1
    ok = k >= 0
    kk = np.clip(k, 0, None)
    moving = (np.abs(C[kk, 1]) > STAT_VX) | (np.abs(C[kk, 2]) > STAT_WZ)
    return ok & moving & (grid - C[kk, 0] <= CMD_HOLD_S)


def check_poses(P: Optional[np.ndarray], C: Optional[np.ndarray] = None, span=None
                ) -> Tuple[List[str], dict]:
    """(problems, stats); problems empty = looks fine. P, C, span: see read_poses."""
    if P is None:
        return [f"no {POSE_TOPIC} in the bag"], {}
    if len(P) < MIN_POSES:
        return [f"only {len(P)} OptiTrack poses"], {"n": len(P)}
    # recording order, not sorted by header stamp: a clock step (stamps going back, 12/02 bag_07)
    # would otherwise interleave poses into fake jumps
    t = P[:, 0]
    dt = np.maximum(np.diff(t), 0.0)
    dth = np.diff(P[:, 8])
    back = float(-dth.min()) if len(dth) and dth.min() < 0 else 0.0
    pos_dth = dth[dth > 0]
    rate = 1.0 / float(np.median(pos_dth)) if len(pos_dth) else 0.0
    pitch, roll = pitch_roll(P[:, 4], P[:, 5], P[:, 6], P[:, 7])
    bad_att = (np.abs(np.degrees(pitch)) > ATT_MAX_DEG) | (np.abs(np.degrees(roll)) > ATT_MAX_DEG)
    step = np.hypot(np.diff(P[:, 1]), np.diff(P[:, 2]))
    # a jump: consecutive poses (by stamp, 0 < dt < GAP_S) far apart; poses delivered out of
    # order under network load (12/01 camera test: stamps +-0.45 s between neighbours) aren't
    jumps = int(((step > JUMP_M) & (dth > 0) & (dth < GAP_S)).sum())
    # OptiTrack lost (gap > GAP_S since the last pose, or the pose repeated exactly = frozen
    # stream) while the rover is commanded to move, on a GRID_S grid over the recording
    t0, t1 = (span if span is not None else (float(t.min()), float(t.max())))
    grid = np.arange(min(t0, float(t.min())), max(t1, float(t.max())), GRID_S)
    drive = driving_mask(grid, C)
    order = np.argsort(t, kind="stable")
    ts, Ps = t[order], P[order]
    frozen = np.r_[False, np.all(np.diff(Ps[:, 1:8], axis=0) == 0.0, axis=1)]
    k = np.searchsorted(ts, grid, side="right") - 1
    kk = np.clip(k, 0, None)
    have = (k >= 0) & (grid - ts[kk] <= GAP_S) & ~frozen[kk]
    t_drive = float(drive.sum() * GRID_S)
    lost = float((drive & ~have).sum() * GRID_S)
    stats = {"n": int(len(P)), "dur_s": float(t.max() - t.min()), "rate_hz": rate,
             "att_bad_frac": float(bad_att.mean()),
             "att_max_deg": float(np.degrees(max(np.abs(pitch).max(), np.abs(roll).max()))),
             "jumps": jumps, "drive_s": t_drive,
             "gap_frac": lost / t_drive if t_drive >= MIN_DRIVE_S else 0.0, "clock_back_s": back}
    problems = []
    if stats["att_bad_frac"] > ATT_MAX_FRAC:
        problems.append(f"{100 * stats['att_bad_frac']:.0f}% of the poses with |pitch| or |roll| > "
                        f"{ATT_MAX_DEG:g} deg (max {stats['att_max_deg']:.0f} deg) -- rigid body "
                        f"flipped / mis-tracked?")
    if rate < MIN_RATE_HZ:
        problems.append(f"OptiTrack rate {rate:.0f} Hz (< {MIN_RATE_HZ:g})")
    if jumps > MAX_JUMPS:
        problems.append(f"{jumps} pose jumps > {100 * JUMP_M:g} cm between consecutive poses")
    if stats["gap_frac"] > MAX_GAP_FRAC:
        problems.append(f"no OptiTrack for {100 * stats['gap_frac']:.0f}% of the driving time "
                        f"(gaps > {GAP_S:g} s / frozen pose)")
    return problems, stats


def check_bag(bag: Path) -> Tuple[List[str], dict]:
    try:
        P, C, span = read_poses(Path(bag))
    except Exception as e:   # unreadable bag: that's faulty too
        return [f"could not read the bag ({e})"], {}
    return check_poses(P, C, span)


def live_pose_problem(att, age_s) -> Optional[str]:
    """autonomous_trials' check of the live pose before a trial: att (pitch, roll) rad or None,
    age_s = seconds since the last pose."""
    if att is None or age_s is None or age_s > LIVE_STALE_S:
        return f"no rover pose for {'ever' if age_s is None else f'{age_s:.1f} s'}"
    p, r = (math.degrees(a) for a in att)
    if abs(p) > ATT_MAX_DEG or abs(r) > ATT_MAX_DEG:
        return (f"live pose pitch {p:.0f} deg, roll {r:.0f} deg (> {ATT_MAX_DEG:g}) -- rigid body "
                f"flipped / mis-tracked? Re-select it in Motive")
    return None


# ── operator decision (autonomous_trials <-> bag_check_prompt) ────────────────
# stdin is not a terminal under ros2 launch: autonomous_trials writes PENDING_FILE (what and why)
# into the bag dir and waits for DECISION_FILE ("continue" / "stop"), written by
# `ros2 run nav2_stack bag_check_prompt BAG_DIR` in a second terminal (or by hand with echo).
PENDING_FILE = "BAG_CHECK_PENDING"
DECISION_FILE = "BAG_CHECK_DECISION"
CHECKS_CSV = "bag_checks.csv"


def write_pending(bag_dir: Path, what: str, problems: List[str]):
    import json
    (bag_dir / DECISION_FILE).unlink(missing_ok=True)
    tmp = bag_dir / (PENDING_FILE + ".tmp")
    tmp.write_text(json.dumps({"what": what, "problems": problems}))
    tmp.replace(bag_dir / PENDING_FILE)


def read_decision(bag_dir: Path) -> Optional[str]:
    """'continue', 'stop' or None (not decided yet / unreadable)."""
    try:
        d = (bag_dir / DECISION_FILE).read_text().strip().lower()
    except OSError:
        return None
    return d if d in ("continue", "stop") else None


def clear_pending(bag_dir: Path):
    (bag_dir / PENDING_FILE).unlink(missing_ok=True)
    (bag_dir / DECISION_FILE).unlink(missing_ok=True)


def append_check(bag_dir: Path, what: str, result: str, problems: List[str], stats: dict):
    """bag_checks.csv: one row per check (ok / approved / rejected)."""
    import csv
    import time
    path = bag_dir / CHECKS_CSV
    new = not path.exists()
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["time", "what", "result", "problems", "n_poses", "rate_hz", "att_bad_frac",
                        "att_max_deg", "jumps", "gap_frac"])
        w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), what, result, "; ".join(problems)]
                   + [("" if stats.get(k) is None else f"{stats[k]:.4g}")
                      for k in ("n", "rate_hz", "att_bad_frac", "att_max_deg", "jumps", "gap_frac")])


def prompt_main():
    """ros2 run nav2_stack bag_check_prompt BAG_DIR: keep it open in a second terminal during a
    run; whenever autonomous_trials pauses on a faulty-looking bag (or live pose) it shows why and
    asks: ENTER = continue the run, q = stop it."""
    import json
    import time
    if len(sys.argv) != 2:
        sys.exit("usage: ros2 run nav2_stack bag_check_prompt BAG_DIR")
    bag_dir = Path(sys.argv[1]).expanduser().resolve()
    pending = bag_dir / PENDING_FILE
    print(f"watching {bag_dir} for bag-check pauses (Ctrl-C to quit this helper; the run goes on)",
          flush=True)
    try:
        while True:
            while not pending.exists() or read_decision(bag_dir) is not None:
                time.sleep(0.5)
            try:
                info = json.loads(pending.read_text())
            except (OSError, ValueError):
                time.sleep(0.2)
                continue
            print("\n" + "=" * 78)
            print(f"autonomous_trials PAUSED: {info.get('what')} looks faulty")
            for p in info.get("problems", []):
                print(f"  - {p}")
            print("=" * 78)
            while True:
                ans = input("ENTER = continue the run (accept this one), q = stop the run: ").strip().lower()
                if ans in ("", "c", "continue"):
                    decision = "continue"
                    break
                if ans in ("q", "stop"):
                    if input("really stop the run? [y/N] ").strip().lower() in ("y", "yes"):
                        decision = "stop"
                        break
                    continue
            if not pending.exists():
                print("(already answered elsewhere -- nothing sent)")
                continue
            (bag_dir / DECISION_FILE).write_text(decision + "\n")
            t0 = time.monotonic()
            while pending.exists() and time.monotonic() - t0 < 30.0:
                time.sleep(0.2)
            print(f"sent '{decision}'" + ("" if not pending.exists() else
                                          " -- autonomous_trials hasn't picked it up yet (is it running?)"),
                  flush=True)
            if decision == "stop":
                return
    except (KeyboardInterrupt, EOFError):
        print()


def main():
    bags = []
    for a in sys.argv[1:]:
        a = Path(a).expanduser()
        if (a / "metadata.yaml").exists():
            bags.append(a)
        else:
            bags += sorted(b for b in a.iterdir() if (b / "metadata.yaml").exists())
    n_bad = 0
    for b in bags:
        problems, s = check_bag(b)
        n_bad += bool(problems)
        info = (f"n {s['n']:6d} {s['rate_hz']:5.0f} Hz att>{ATT_MAX_DEG:g} {100 * s['att_bad_frac']:5.1f}% "
                f"max {s['att_max_deg']:5.1f} jumps {s['jumps']:3d} lost {100 * s['gap_frac']:5.1f}%"
                + (f" (stamps step back {s['clock_back_s']:.2f} s)" if s["clock_back_s"] > 0.05 else "")
                if "rate_hz" in s else "")
        print(f"{'FAULTY' if problems else 'ok    '} {b.parent.name}/{b.name:12s} {info}"
              + (f"  <- {'; '.join(problems)}" if problems else ""), flush=True)
    print(f"{n_bad}/{len(bags)} flagged")


if __name__ == "__main__":
    main()
