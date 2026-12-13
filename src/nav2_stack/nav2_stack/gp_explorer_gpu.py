#!/usr/bin/env python3
"""
GP Exploration — GPyTorch/CUDA alternative to gp_explorer.py

Key differences from gp_explorer.py:
  - Trains an ExactGP on GPU via GPyTorch (same O(n³) Cholesky, but CUDA-accelerated)
  - All Nav2 paths are collected first; then Cohn ALC is computed in a single
    batched GPU pass using the factored posterior covariance formula, avoiding
    the 500 sequential sklearn predict() calls that are the main bottleneck
  - Falls back transparently to CPU when CUDA is unavailable

Factored ALC formula (computed once for all stacked path points):

    L        = chol(K(X_train, X_train) + σ²I)       (n_train × n_train)
    A        = L⁻¹ K(X_train, X_ref)                 (n_train × n_ref)   — once
    B_chunk  = L⁻¹ K(X_train, chunk)                 (n_train × chunk)   — per chunk
    σ²_i     = outputscale − ||B_chunk[:,i]||² + σ²  (posterior obs variance)
    K_post   = K(chunk, X_ref) − B_chunk.T @ A       (chunk × n_ref)
    ALC_i    = ||K_post[i,:]||² / σ²_i

Usage (identical to gp_explorer.py, plus --n-iter):
    python3 gp_explorer_gpu.py --bag-dir /path/to/bags --name run1
"""

import argparse
import random
import re
import sys
import time
from pathlib import Path

import numpy as np
import torch
import gpytorch
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rcl_interfaces.srv import GetParameters
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore
try:                                    # run as a script next to rover_geometry.py
    import rover_geometry
except ImportError:                     # imported from the package
    from nav2_stack import rover_geometry


# ── Map config — must match map.yaml ──────────────────────────────────────────
MAP_RES    = 0.2
MAP_ORIG_X = -5.0
MAP_ORIG_Y = -5.0
INFLATION  = 0.75

# ── Nav2 settings ─────────────────────────────────────────────────────────────
GLOBAL_FRAME = 'world'
PLANNER_ID   = 'GridBased'  # fallback only -- see GPExplorer._resolve_planner_id()

# ── Internal constants ─────────────────────────────────────────────────────────
POSE_TOPIC         = '/FitRosey_passive/pose'
# bags before 2026-10-27 recorded the rigid body under its old Motive name
POSE_TOPICS        = (POSE_TOPIC, '/FitRosey_V1/pose')
# the rover's current pose (base_link: rover centre, true heading) -- rover_pose node. Bags are
# read from the rigid-body topic above and converted to base_link (rover_geometry), so old and new
# bags give the same positions.
LIVE_POSE_TOPIC    = '/rover/pose'
N_REF_POINTS       = 200
MAX_PATH_PTS       = 100
# GP training data: one point per GP_CELL x GP_CELL m grid cell (mean x, y, z
# of all poses in it). Every 20th pose used to be kept instead, which grew
# without bound (11k points after 45 bags, exact-GP cost ~ n^3); the arena has
# only ~1600 cells at 10 cm, so this caps the GP size for good. A cell driven
# many times counts the same as one driven once -- fine for finding
# unexplored areas.
GP_CELL            = 0.10
STATIONARY_THRESH  = 0.001


# ── GPyTorch model ─────────────────────────────────────────────────────────────

class TerrainGP(gpytorch.models.ExactGP):
    def __init__(self, train_x, train_y, likelihood):
        super().__init__(train_x, train_y, likelihood)
        self.mean_module  = gpytorch.means.ConstantMean()
        self.covar_module = gpytorch.kernels.ScaleKernel(
            gpytorch.kernels.RBFKernel()
        )

    def forward(self, x):
        return gpytorch.distributions.MultivariateNormal(
            self.mean_module(x), self.covar_module(x)
        )


def train_gp(X: np.ndarray, z: np.ndarray,
             device: torch.device, n_iter: int = 100):
    """Train ExactGP with Adam; return (model, likelihood) in eval mode."""
    train_x = torch.tensor(X, dtype=torch.float32, device=device)
    train_y = torch.tensor(z, dtype=torch.float32, device=device)

    likelihood = gpytorch.likelihoods.GaussianLikelihood().to(device)
    model      = TerrainGP(train_x, train_y, likelihood).to(device)

    model.train()
    likelihood.train()

    optimizer = torch.optim.Adam(model.parameters(), lr=0.1)
    mll       = gpytorch.mlls.ExactMarginalLogLikelihood(likelihood, model)

    t0 = time.time()
    for i in range(n_iter):
        optimizer.zero_grad()
        output = model(train_x)
        loss   = -mll(output, train_y)
        loss.backward()
        optimizer.step()
        if (i + 1) % 25 == 0:
            ls  = model.covar_module.base_kernel.lengthscale.item()
            out = model.covar_module.outputscale.item()
            nz  = model.likelihood.noise.item()
            print(f'  iter {i+1:3d}/{n_iter}  loss={loss.item():.4f}'
                  f'  ls={ls:.4f}  outputscale={out:.4f}  noise={nz:.6f}')

    elapsed = time.time() - t0
    print(f'  training done in {elapsed:.1f}s on {device}')
    model.eval()
    likelihood.eval()
    return model, likelihood


# ── Batched Cohn ALC on GPU ────────────────────────────────────────────────────

def batch_cohn_alc(model: TerrainGP,
                   device: torch.device,
                   all_paths: list,
                   X_ref: np.ndarray,
                   chunk_size: int = 8000) -> list:
    """
    Compute Cohn ALC for all paths in a single (chunked) GPU pass.

    Precomputes L and A once, then evaluates every stacked path point together
    rather than calling model.predict() 500 times.  Peak GPU memory scales with
    chunk_size × n_train (default: ~32 MB per chunk at n_train=1000).
    """
    if not all_paths:
        return []

    train_x   = model.train_inputs[0]                  # (n_train, 2) on device
    n_train   = train_x.shape[0]
    noise_var = model.likelihood.noise.item()           # scalar float

    with torch.no_grad():
        # ── K_train + σ²I and its Cholesky ─────────────────────────────────
        K_train = model.covar_module(train_x).to_dense()          # (n_train, n_train)
        # Add noise + small jitter for numerical stability
        K_noisy = K_train + (noise_var + 1e-5) * torch.eye(n_train, device=device)
        L       = torch.linalg.cholesky(K_noisy)                  # lower triangular

        # ── A = L⁻¹ K(X_train, X_ref)  ─────────────────────────────────────
        ref_t      = torch.tensor(X_ref, dtype=torch.float32, device=device)
        K_tr       = model.covar_module(train_x, ref_t).to_dense()  # (n_train, n_ref)
        A          = torch.linalg.solve_triangular(L, K_tr, upper=False)  # (n_train, n_ref)

        outputscale = model.covar_module.outputscale.item()        # k(x,x) for RBF

        # ── Stack all path points and allocate output ────────────────────────
        path_lengths = [len(p) for p in all_paths]
        path_cat     = np.concatenate(all_paths, axis=0)           # (total, 2)
        total        = len(path_cat)
        alc_pts      = torch.empty(total, dtype=torch.float32, device=device)

        # ── Chunk loop ───────────────────────────────────────────────────────
        for start in range(0, total, chunk_size):
            end     = min(start + chunk_size, total)
            chunk_t = torch.tensor(path_cat[start:end],
                                   dtype=torch.float32, device=device)
            chunk_n = end - start

            # K(X_train, chunk): (n_train, chunk_n)
            K_chunk = model.covar_module(train_x, chunk_t).to_dense()

            # B_chunk = L⁻¹ K_chunk: (n_train, chunk_n)
            B_chunk = torch.linalg.solve_triangular(L, K_chunk, upper=False)

            # Posterior obs variance = k(x*,x*) − ||b||² + σ²_noise
            sigma2 = (outputscale - (B_chunk ** 2).sum(dim=0) + noise_var
                      ).clamp_min(1e-12)                           # (chunk_n,)

            # Prior and posterior cross-covariance: (chunk_n, n_ref)
            K_cr_prior = model.covar_module(chunk_t, ref_t).to_dense()
            K_cr_post  = K_cr_prior - B_chunk.T @ A

            # ALC contribution per point: ||k_post_cross||² / σ²
            alc_pts[start:end] = (K_cr_post ** 2).sum(dim=1) / sigma2

    # Aggregate per path on CPU
    alc_cpu = alc_pts.cpu().numpy()
    scores  = []
    offset  = 0
    for length in path_lengths:
        scores.append(float(alc_cpu[offset:offset + length].sum()))
        offset += length
    return scores


# ── Bag loading ────────────────────────────────────────────────────────────────

_GEOMETRY = None


def _geometry():
    global _GEOMETRY
    if _GEOMETRY is None:
        _GEOMETRY = rover_geometry.load()
    return _GEOMETRY


def wheel_tracks(pts: np.ndarray) -> np.ndarray:
    """(2n, 2) left and right wheel tracks of a planned base_link path pts (n, 2): each point moved
    sideways by the wheels' half track (config/rover_geometry.yaml), normal to the local path
    direction (front and rear wheels share a track)."""
    half = float(np.abs(_geometry()["wheels"][:, 1]).mean())
    d = np.gradient(pts, axis=0)
    n = np.linalg.norm(d, axis=1, keepdims=True)
    d = np.where(n > 1e-9, d / np.maximum(n, 1e-9), np.array([1.0, 0.0]))
    normal = np.column_stack([-d[:, 1], d[:, 0]])
    return np.vstack([pts + half * normal, pts - half * normal])


def moving_span(X: np.ndarray) -> slice:
    """Index slice of X without the stationary start and end (see trim_stationary)."""
    if len(X) < 2:
        return slice(0, len(X))
    disp = np.linalg.norm(np.diff(X, axis=0), axis=1)
    moving = np.where(disp > STATIONARY_THRESH)[0]
    if len(moving) == 0:
        return slice(0, 0)
    return slice(moving[0], moving[-1] + 2)


def trim_stationary(X: np.ndarray, z: np.ndarray):
    if len(X) < 2:
        return X, z
    disp   = np.linalg.norm(np.diff(X, axis=0), axis=1)
    moving = np.where(disp > STATIONARY_THRESH)[0]
    if len(moving) == 0:
        return X[:0], z[:0]
    start, end = moving[0], moving[-1] + 1
    return X[start:end + 1], z[start:end + 1]


# What the terrain GP is fit on (11/22, Phase 2): "contacts" = the four wheel contact points of every
# pose (rover_geometry.wheel_contacts: a map of the ground itself, 4 points per pose, ~1.5x the 10 cm
# cells of the centre track); "centre" = the base_link position and height (before 11/22).
MAP_POINTS = "contacts"


def load_bags(bag_dir: Path, bags=None, points=None):
    """(X (n,2), z (n,)) training points of the terrain GP, one per GP_CELL cell: the wheel contact
    points (MAP_POINTS / points="contacts") or the base_link position (points="centre") of every
    pose of every bag (rigid-body poses converted through config/rover_geometry.yaml).
    bags: read exactly these bag directories instead of every one in bag_dir
    (dynamics_retrain's terrain map, which must not read a bag still recording)."""
    points = points or MAP_POINTS
    try:
        typestore = get_typestore(Stores.ROS2_JAZZY)
    except AttributeError:
        typestore = get_typestore(Stores.ROS2_HUMBLE)

    if bags is not None:
        bag_dirs = list(bags)
    else:
        bag_dirs = sorted(p for p in bag_dir.iterdir()
                          if p.is_dir() and (p / 'metadata.yaml').exists())
    if not bag_dirs:
        sys.exit(f'[error] No bags found in {bag_dir}')

    X_list, z_list = [], []
    for bag in bag_dirs:
        print(f'  reading {bag.name} …', flush=True)
        bag_X, bag_z = [], []
        with Reader(bag) as reader:
            pose_topic = next((t for t in POSE_TOPICS if t in reader.topics), None)
            if pose_topic is None:
                print(f'    skipping — none of {POSE_TOPICS} present')
                continue
            conns = [c for c in reader.connections if c.topic == pose_topic]
            bag_q = []
            for conn, _, rawdata in reader.messages(connections=conns):
                msg = typestore.deserialize_cdr(rawdata, conn.msgtype)
                bag_X.append([msg.pose.position.x, msg.pose.position.y])
                bag_z.append(msg.pose.position.z)
                o = msg.pose.orientation
                bag_q.append([o.x, o.y, o.z, o.w])
        if not bag_X:
            continue
        bag_X = np.array(bag_X, dtype=float)
        bag_z = np.array(bag_z, dtype=float)
        rot_bl = None
        if pose_topic == POSE_TOPIC:
            # rigid body (rear-right marker) -> base_link (rover centre), config/rover_geometry.yaml
            pos_bl, rot_bl = rover_geometry.base_link_poses(
                _geometry(), np.column_stack([bag_X, bag_z]), np.array(bag_q, dtype=float))
            bag_X, bag_z = pos_bl[:, :2], pos_bl[:, 2]
        else:
            print(f'    {pose_topic}: old rigid body, no base_link calibration -- used as is')
        n_raw = len(bag_X)
        span = moving_span(bag_X)
        bag_X, bag_z = bag_X[span], bag_z[span]
        print(f'    {n_raw} raw → {len(bag_X)} after trimming stationary ends')
        if points == "contacts" and rot_bl is not None and len(bag_X):
            c = rover_geometry.wheel_contacts(_geometry(), np.column_stack([bag_X, bag_z]), rot_bl[span])
            bag_X, bag_z = c[:, :, :2].reshape(-1, 2), c[:, :, 2].reshape(-1)
        if len(bag_X) == 0:
            print(f'    skipping — no movement detected')
            continue
        X_list.append(bag_X)
        z_list.append(bag_z)

    if not X_list:
        sys.exit('[error] No pose data parsed from any bag')

    X = np.concatenate(X_list)
    z = np.concatenate(z_list)
    n_poses = len(X)
    X, z = bin_to_cells(X, z, GP_CELL)
    print(f'  {n_poses} {points} points → {len(X)} training points (one per {GP_CELL * 100:.0f} cm cell)')
    return X, z


def bin_to_cells(X: np.ndarray, z: np.ndarray, cell: float):
    """Mean (x, y) and z of the poses in each occupied cell x cell grid cell."""
    keys = np.floor(X / cell).astype(np.int64)
    _, inv, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = inv.ravel()
    Xb = np.zeros((len(counts), 2))
    zb = np.zeros(len(counts))
    np.add.at(Xb, inv, X)
    np.add.at(zb, inv, z)
    return Xb / counts[:, None], zb / counts


# ── Map utilities ──────────────────────────────────────────────────────────────

def read_pgm(path: Path) -> np.ndarray:
    with open(path, 'rb') as f:
        def next_token():
            buf = b''
            while True:
                c = f.read(1)
                if c == b'#':
                    f.readline()
                    continue
                if c in (b' ', b'\t', b'\n', b'\r'):
                    if buf:
                        return buf.decode()
                    continue
                buf += c
        assert next_token() == 'P5', 'Only binary P5 PGM supported'
        W, H = int(next_token()), int(next_token())
        int(next_token())
        data = np.frombuffer(f.read(H * W), dtype=np.uint8).reshape(H, W)
    return data


def build_free_mask(pgm_path: Path, clearance_m: float = INFLATION) -> np.ndarray:
    img      = read_pgm(pgm_path)
    occupied = img < 128
    dist_px  = distance_transform_edt(~occupied)
    return dist_px >= (clearance_m / MAP_RES)


def pixel_to_world(col: int, row: int, H: int):
    wx = MAP_ORIG_X + (col + 0.5) * MAP_RES
    wy = MAP_ORIG_Y + (H - 1 - row + 0.5) * MAP_RES
    return wx, wy


# When nothing fits at --min-dist (e.g. the rover is in the middle of the
# arena, where no free point is 2.5 m away), retry with these shorter
# distances before giving up -- only the ones below --min-dist are used.
MIN_DIST_FALLBACKS = (0.75,)   # 12/10: was (2.0, 1.5) with --min-dist 2.5


def sample_candidates(free_mask: np.ndarray, current_xy: np.ndarray,
                      current_yaw: float, n: int, min_dist: float,
                      max_dist: float = 0.0) -> np.ndarray:
    """Up to n free cells at least min_dist (fallbacks MIN_DIST_FALLBACKS) and, with max_dist > 0,
    at most max_dist straight-line from the rover (--max-path-length: a planned path is never
    shorter than the straight line, so goals further away could only be rejected after planning)."""
    if max_dist > 0:
        near = sample_candidates(free_mask, current_xy, current_yaw, n, min_dist, -max_dist)
        if near is not None:
            return near
        print(f'  [warn] no candidates within {max_dist:g} m -- sampling without the max distance')
        max_dist = 0.0
    H, W = free_mask.shape
    rows, cols = np.where(free_mask)
    for dist in [min_dist] + [d for d in MIN_DIST_FALLBACKS if d < min_dist]:
        perm = np.random.permutation(len(rows))
        out = []
        for i in perm:
            wx, wy = pixel_to_world(cols[i], rows[i], H)
            d = np.hypot(wx - current_xy[0], wy - current_xy[1])
            if d < dist or (max_dist < 0 and d > -max_dist):
                continue
            # 12/10: no heading filter any more (goals 60-120 deg to either side were dropped);
            # with 0.7 m planner turns they are reachable, and the score divides by the planned
            # path length anyway
            out.append([wx, wy])
            if len(out) == n:
                break
        if out:
            if dist < min_dist:
                print(f'  [warn] no candidates >= {min_dist} m away -- relaxed min-dist to {dist} m '
                      f'({len(out)} candidates)')
            return np.array(out)
    if max_dist < 0:            # the max-distance attempt found nothing: caller falls back
        return None
    sys.exit(f'[error] No valid candidates (min-dist tried down to '
             f'{min([min_dist] + list(MIN_DIST_FALLBACKS))} m) — check map, --current-yaw')


def reference_grid(free_mask: np.ndarray, n: int) -> np.ndarray:
    H, W = free_mask.shape
    rows, cols = np.where(free_mask)
    idx = np.random.choice(len(rows), size=min(n, len(rows)), replace=False)
    return np.array([pixel_to_world(cols[i], rows[i], H) for i in idx])


# ── ROS2 node ─────────────────────────────────────────────────────────────────

class GPExplorer(Node):
    def __init__(self):
        super().__init__('gp_explorer_gpu')
        self._ac   = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self._pose = None
        self._planner_id = None
        self.create_subscription(PoseStamped, LIVE_POSE_TOPIC, self._pose_cb, 10)

    def _resolve_planner_id(self) -> str:
        # Single source of truth: the first entry of planner_server's
        # planner_plugins (nav2_param2.yaml), queried from the live node so this
        # always matches what is actually loaded. Falls back to PLANNER_ID.
        if self._planner_id is not None:
            return self._planner_id
        self._planner_id = PLANNER_ID
        cli = self.create_client(GetParameters, '/planner_server/get_parameters')
        if cli.wait_for_service(timeout_sec=5.0):
            future = cli.call_async(GetParameters.Request(names=['planner_plugins']))
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            res = future.result()
            if res is not None and res.values and res.values[0].string_array_value:
                self._planner_id = res.values[0].string_array_value[0]
        else:
            self.get_logger().warn(
                f'planner_server/get_parameters unavailable, using fallback {PLANNER_ID}')
        self.destroy_client(cli)
        print(f'  planner_id: {self._planner_id}', flush=True)
        return self._planner_id

    def _pose_cb(self, msg: PoseStamped):
        self._pose = msg

    def get_current_pose(self):
        print(f'  waiting for pose on {LIVE_POSE_TOPIC} …', flush=True)
        while self._pose is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        p   = self._pose.pose
        q   = p.orientation
        yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('xyz')[2]
        # [pitch, roll] of the rover now (gp_novel, terrain runs without a terrain model yet)
        self.attitude = (float(np.arcsin(np.clip(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0))),
                         float(np.arctan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x ** 2 + q.y ** 2))))
        print(f'  pose received: x={p.position.x:.3f}  y={p.position.y:.3f}'
              f'  yaw={np.rad2deg(yaw):.1f}°')
        return p.position.x, p.position.y, yaw

    def compute_path(self, sx: float, sy: float,
                     gx: float, gy: float, syaw: float = 0.0) -> np.ndarray | None:
        """Planned path (N, 3) [x, y, yaw] (yaw: gp_novel's direction / curvature), or None."""
        if not self._ac.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('compute_path_to_pose action server not available')
            sys.exit(1)
        goal = ComputePathToPose.Goal()
        goal.use_start  = True
        goal.planner_id = self._resolve_planner_id()
        # start = the rover's actual heading (syaw), as Nav2 plans the trial from it. 12/11: was
        # heading 0 (east) for every candidate -- the scored paths differed from the driven plans
        # (12/10 GP run: max gap median 0.67 m, short goals behind the rover scored ~1.1 m but
        # needed ~3 m). The goal keeps heading 0 (GridBasedCustom ignore_goal_heading).
        for pose, (px, py, yaw) in ((goal.start, (sx, sy, syaw)), (goal.goal, (gx, gy, 0.0))):
            pose.header.frame_id    = GLOBAL_FRAME
            pose.header.stamp       = self.get_clock().now().to_msg()
            pose.pose.position.x    = float(px)
            pose.pose.position.y    = float(py)
            pose.pose.orientation.z = float(np.sin(yaw / 2.0))
            pose.pose.orientation.w = float(np.cos(yaw / 2.0))
        future = self._ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            return None
        res_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future, timeout_sec=10.0)
        res = res_future.result()
        if res is None:
            return None
        poses = res.result.path.poses
        if not poses:
            return None
        return np.array([[p.pose.position.x, p.pose.position.y,
                          2.0 * np.arctan2(p.pose.orientation.z, p.pose.orientation.w)] for p in poses])


# ── Main ──────────────────────────────────────────────────────────────────────

def previous_start(bag_dir: Path, name: str):
    """Where the previous trial started: the first point of the path planned
    for it (<bag_dir>/traj_{NN-1}_path.csv). None for the first trial or if
    that file is missing."""
    m = re.fullmatch(r'(.*?)(\d+)', name)
    if not m or int(m.group(2)) <= 1:
        return None
    prev = bag_dir / f'{m.group(1)}{int(m.group(2)) - 1:0{len(m.group(2))}d}_path.csv'
    if not prev.exists():
        return None
    lines = prev.read_text().splitlines()
    if len(lines) < 2:
        return None
    x, y = (float(v) for v in lines[1].split(',')[:2])
    return np.array([x, y])


def main():
    parser = argparse.ArgumentParser(
        description='GP exploration with GPyTorch/CUDA (GPU-accelerated alternative to gp_explorer.py)')
    parser.add_argument('--bag-dir',       required=True, type=Path,
                        help='Directory containing ros2 bag subdirectories')
    parser.add_argument('--map',
                        default=Path(__file__).resolve().parent.parent / 'maps' / 'map.pgm',
                        type=Path, help='Path to map.pgm')
    parser.add_argument('--n-samples',     default=500,  type=int,
                        help='Number of candidate goals to evaluate')
    parser.add_argument('--min-dist',      default=1.0,  type=float,
                        help='Minimum distance from current pose to any candidate (m); 12/10: '
                             'was 2.5')
    parser.add_argument('--min-clearance', default=INFLATION, type=float,
                        help='Minimum clearance from obstacles (m); >= inflation_radius. 12/10: '
                             'INFLATION (0.75, = lawnmower lanes and the gp_uncertainty evaluation '
                             'grid), was 1.0')
    parser.add_argument('--name',          required=True, type=str,
                        help='Run name — saved as <bag-dir>/<name>_path.csv')
    parser.add_argument('--max-path-length', default=3.0, type=float,
                        help='Only score candidates whose planned path is at most this long (m); '
                             'goals are also only sampled within this straight-line distance. If '
                             'no candidate qualifies, all are scored (warned). Default 3.0 (12/12); '
                             '0 = off')
    parser.add_argument('--n-iter',        default=100,  type=int,
                        help='Adam iterations for GP hyperparameter training (default 100)')
    parser.add_argument('--revisit-sigma', default=1.0,  type=float,
                        help='Soft penalty on goals near where the previous trial started: '
                             'score x (1 - exp(-d^2 / (2 sigma^2))), sigma in m; 0 disables '
                             '(default 1.0)')
    parser.add_argument('--novelty-weight', default=0.0, type=float,
                        help='waypoint_mode gp_novel: score = (1 - W) x coverage + W x novelty of the '
                             'dynamics-model inputs along the path (command_novelty.py), both rescaled '
                             '0..1 over the candidates. 0 = coverage only (gp, default)')
    parser.add_argument('--novelty-model', default='kinematics', type=str,
                        help='gp_novel: the dynamics model the controller runs now (TorchScript .pt), '
                             'or "kinematics"; the predicted commands invert it')
    parser.add_argument('--novelty-history', default=0, type=int,
                        help='gp_novel: past steps in the NN input windows (nn_history_steps)')
    parser.add_argument('--novelty-terrain', action='store_true',
                        help='gp_novel: input windows with [pitch, roll] (terrain runs)')
    parser.add_argument('--novelty-fmean', default=[0.00372449, -0.03188930], type=float, nargs=2,
                        help='gp_novel: [vx, wz] normalization mean (nav2_param2.yaml linear_model.fmean)')
    parser.add_argument('--novelty-fstd', default=[0.19342424, 0.31374899], type=float, nargs=2,
                        help='gp_novel: [vx, wz] normalization std (linear_model.fstd)')
    parser.add_argument('--pose-csv', default=None, type=Path,
                        help='Where to write the chosen goal (default: <pkg>/pose.csv)')
    parser.add_argument('--seed', default=None, type=int,
                        help='Seed numpy/torch/random (offline testing; default: unseeded)')
    args = parser.parse_args()
    if args.seed is not None:
        random.seed(args.seed)
        np.random.seed(args.seed)
        torch.manual_seed(args.seed)

    if args.min_clearance < INFLATION:
        print(f'[warn] --min-clearance {args.min_clearance} m < inflation {INFLATION} m; raising')
        args.min_clearance = INFLATION

    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    print(f'\n[gpu] device: {device}', end='')
    if device.type == 'cuda':
        print(f'  ({torch.cuda.get_device_name(0)})', end='')
    print()

    # ── 1. Train GP ───────────────────────────────────────────────────────────
    print('\n[1/5] Loading bags and training GP …')
    X_train, z_train = load_bags(args.bag_dir)
    model, likelihood = train_gp(X_train, z_train, device, args.n_iter)

    # ── 2. Pose + candidates ──────────────────────────────────────────────────
    print('\n[2/5] Getting current pose and sampling candidates …')
    rclpy.init()
    node = GPExplorer()
    cx, cy, cyaw = node.get_current_pose()
    current_xy = np.array([cx, cy])

    sample_mask = build_free_mask(args.map, args.min_clearance)
    candidates  = sample_candidates(sample_mask, current_xy, cyaw,
                                    args.n_samples, args.min_dist, args.max_path_length)
    # 12/10: the ALC reference points are gp_uncertainty's evaluation grid (the coverage metric
    # the runs are compared on), the same every call -- was N_REF_POINTS random free cells
    # (ref_mask), re-drawn every call
    try:
        import gp_uncertainty as gpu_eval
    except ImportError:
        from nav2_stack import gp_uncertainty as gpu_eval
    X_ref = gpu_eval.evaluation_grid(args.map)
    print(f'  {len(candidates)} candidates, {len(X_ref)} reference points (evaluation grid)')

    # ── 3. Collect all Nav2 paths (ALC deferred to batch GPU step) ────────────
    print('\n[3/5] Planning paths via Nav2 …')
    valid_goals    = []
    valid_paths    = []   # full paths for saving
    valid_paths_yaw = []  # the same with the pose heading (gp_novel)
    eval_paths     = []   # downsampled for ALC
    path_lengths_m = []

    for i, (gx, gy) in enumerate(candidates):
        pts_yaw = node.compute_path(cx, cy, gx, gy, cyaw)
        if pts_yaw is None or len(pts_yaw) < 2:
            continue
        pts = pts_yaw[:, :2]
        length = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
        if length < 0.05:
            continue

        if len(pts) > MAX_PATH_PTS:
            idx      = np.linspace(0, len(pts) - 1, MAX_PATH_PTS, dtype=int)
            pts_eval = pts[idx]
        else:
            pts_eval = pts

        valid_goals.append((gx, gy))
        valid_paths.append(pts)
        valid_paths_yaw.append(pts_yaw)
        # the GP map is of the wheel contacts (MAP_POINTS): score where the wheels will run
        eval_paths.append(wheel_tracks(pts_eval) if MAP_POINTS == "contacts" else pts_eval)
        path_lengths_m.append(length)

        if (i + 1) % 20 == 0 or i == len(candidates) - 1:
            print(f'  [{i+1}/{len(candidates)}]  valid paths so far: {len(valid_goals)}',
                  flush=True)

    # The paths are planned; a slow middleware close (rmw_zenoh: "close operation
    # timed out") must not crash the run and make autonomous_trials retry/abort.
    try:
        node.destroy_node()
        rclpy.shutdown()
    except Exception as e:
        print(f'  WARNING: ROS shutdown failed ({e}) -- continuing, paths are already planned',
              flush=True)

    # --max-path-length: only paths up to that length are scored
    if args.max_path_length > 0 and valid_goals:
        keep = [k for k, L in enumerate(path_lengths_m) if L <= args.max_path_length]
        print(f'  max path length {args.max_path_length:g} m: {len(keep)} of {len(valid_goals)} '
              f'planned paths qualify', flush=True)
        if keep:
            valid_goals    = [valid_goals[k] for k in keep]
            valid_paths    = [valid_paths[k] for k in keep]
            valid_paths_yaw = [valid_paths_yaw[k] for k in keep]
            eval_paths     = [eval_paths[k] for k in keep]
            path_lengths_m = [path_lengths_m[k] for k in keep]
        else:
            print(f'  [warn] no planned path within {args.max_path_length:g} m -- scoring all '
                  f'{len(valid_goals)} instead', flush=True)

    # ── 4. Batch ALC on GPU ───────────────────────────────────────────────────
    n_valid = len(valid_goals)
    print(f'\n[4/5] Computing Cohn ALC for {n_valid} paths on {device} …')
    t0         = time.time()
    alc_scores = batch_cohn_alc(model, device, eval_paths, X_ref)
    print(f'  batch ALC done in {time.time() - t0:.2f}s')

    scores = [alc / length
              for alc, length in zip(alc_scores, path_lengths_m)]

    # gp_novel: coverage and the novelty of the dynamics-model inputs along the path, each
    # rescaled 0..1 over the candidates, weighted (1 - W) : W
    nov_rows = None
    if args.novelty_weight > 0 and scores:
        try:
            import command_novelty as cn
        except ImportError:
            from nav2_stack import command_novelty as cn
        t0 = time.time()
        model_path = None if args.novelty_model in ('', 'kinematics', 'none') else args.novelty_model
        nov, info = cn.novelty_scores(valid_paths_yaw, model_path, args.bag_dir, args.novelty_fmean,
                                      args.novelty_fstd, args.novelty_history, args.novelty_terrain,
                                      att0=getattr(node, 'attitude', None))
        cov_n, nov_n = cn.minmax(scores), cn.minmax(nov)
        W = min(max(args.novelty_weight, 0.0), 1.0)
        combined = (1.0 - W) * cov_n + W * nov_n
        xy = lambda k: f'({valid_goals[k][0]:.2f}, {valid_goals[k][1]:.2f})'
        print(f'  novelty: model {info["model"]}, {info["n_ref"]} recorded input windows, '
              f'{len(nov)} paths in {time.time() - t0:.1f}s; weight {W:g}; best by coverage '
              f'{xy(int(np.argmax(scores)))}, by novelty {xy(int(np.argmax(nov)))}, '
              f'combined {xy(int(np.argmax(combined)))}', flush=True)
        nov_rows = dict(cov=list(scores), cov_n=cov_n, nov=nov, nov_n=nov_n, info=info, W=W)
        scores = list(combined)

    # don't drive back to where the previous trial started (soft, see --revisit-sigma)
    prev_xy = previous_start(args.bag_dir, args.name) if args.revisit_sigma > 0 else None
    if prev_xy is not None and scores:
        d2 = np.sum((np.array(valid_goals) - prev_xy) ** 2, axis=1)
        factors = 1.0 - np.exp(-d2 / (2.0 * args.revisit_sigma ** 2))
        print(f'  revisit penalty: previous start ({prev_xy[0]:.2f}, {prev_xy[1]:.2f}), '
              f'sigma {args.revisit_sigma:.2f} m; best unpenalized goal '
              f'{valid_goals[int(np.argmax(scores))]}')
        raw = scores
        scores = [sc * f for sc, f in zip(scores, factors)]
        if nov_rows is not None:
            nov_rows['revisit'] = factors
        for k in np.argsort(scores)[::-1][:5]:
            print(f'    ({valid_goals[k][0]:5.2f}, {valid_goals[k][1]:5.2f})  score {scores[k]:.4g}  '
                  f'(unpenalized {raw[k]:.4g}, x{factors[k]:.2f}, {np.sqrt(d2[k]):.2f} m from start)')

    # ── 5. Report ─────────────────────────────────────────────────────────────
    if not scores:
        print('\n[5/5] No valid path found for any candidate.')
        sys.exit(1)

    best   = int(np.argmax(scores))
    bx, by = valid_goals[best]

    if nov_rows is not None:      # every candidate's terms: reweighting can be redone offline
        csv_path = args.bag_dir / 'novelty_scores.csv'
        new = not csv_path.exists()
        fac = nov_rows.get('revisit', np.ones(len(scores)))
        with open(csv_path, 'a') as f:
            if new:
                f.write('trial,model,weight,goal_x,goal_y,path_len,coverage,coverage_n,novelty,'
                        'novelty_n,revisit_factor,score,pred_steps,pred_wz_max,chosen\n')
            for k in range(len(scores)):
                f.write(f'{args.name},{nov_rows["info"]["model"]},{nov_rows["W"]:g},'
                        f'{valid_goals[k][0]:.4f},{valid_goals[k][1]:.4f},{path_lengths_m[k]:.3f},'
                        f'{nov_rows["cov"][k]:.6g},{nov_rows["cov_n"][k]:.4f},{nov_rows["nov"][k]:.6g},'
                        f'{nov_rows["nov_n"][k]:.4f},{fac[k]:.4f},{scores[k]:.6g},'
                        f'{nov_rows["info"]["n_steps"][k]},{nov_rows["info"]["wz_max"][k]:.3f},'
                        f'{int(k == best)}\n')

    out_path = args.bag_dir / f'{args.name}_path.csv'
    with open(out_path, 'w') as f:
        f.write('x,y\n')
        for px, py in valid_paths[best]:
            f.write(f'{px:.6f},{py:.6f}\n')

    pose_csv = args.pose_csv or Path(__file__).resolve().parent.parent / 'pose.csv'
    with open(pose_csv, 'w') as f:
        f.write('x,y,z\n')
        f.write(f'{bx:.6f},{by:.6f},0.0\n')

    print(f'\n[5/5] Best exploration goal:')
    print(f'  x = {bx:.4f}')
    print(f'  y = {by:.4f}')
    print(f'  {"combined" if nov_rows is not None else "ALC / distance"} score = {scores[best]:.6f}'
          + (f' (coverage {nov_rows["cov_n"][best]:.2f}, novelty {nov_rows["nov_n"][best]:.2f})'
             if nov_rows is not None else ''))
    print(f'  planned path length  = {path_lengths_m[best]:.2f} m'
          + (f' (max {args.max_path_length:g} m)' if args.max_path_length > 0 else ''))
    print(f'  ({n_valid} of {len(candidates)} candidates had valid paths)')
    print(f'  planned path saved → {out_path}')
    print(f'  goal pose saved    → {pose_csv}')


if __name__ == '__main__':
    main()
