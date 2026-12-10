#!/usr/bin/env python3
"""Terrain height map of a fixed terrain NN, learned from one run's own bags (12/10).

A terrain model (dynamics_retrain TerrainMLP, TorchScript) carries its ground map as the buffer
`grid` (heights on a grid_res grid from grid_x0/grid_y0); its attitude() reads the wheel-plane
pitch/roll off that map for every rollout step. For runs that must learn the surface from scratch
(GP exploration vs lawnmower, compared on coverage), the run starts with a FLAT map and the map is
rebuilt after every finished bag from that run's bags only. The network weights and the attitude
calibration stay as trained.

The map GP (gp_explorer_gpu's TerrainGP on the wheel contact points, as dynamics_retrain's
build_terrain_map) uses FIXED kernel hyperparameters: fitted on a few bags they are unstable
(bumps, wild length scales). They are the median of per-run fits over earlier runs (one surface
each -- the ground is reshaped between runs, a fit over all runs at once blurs them); the constant
mean is the run's mean height, so unvisited areas stay flat at that level.

    python3 -m nav2_stack.terrain_map hparams --runs DIR [DIR ...] --out hparams.json
    python3 -m nav2_stack.terrain_map flat --model fixed.pt --out flat.pt
    python3 -m nav2_stack.terrain_map refresh --model fixed.pt --hparams hparams.json \
        --bag-dir RUN_DIR --out RUN_DIR/terrain_maps/after_bag_03.pt
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch

try:
    import gp_explorer_gpu as gpx
except ImportError:
    from nav2_stack import gp_explorer_gpu as gpx

CPU = torch.device("cpu")


def run_bags(run_dir: Path):
    """The finished bags of a run directory (every subdirectory with a metadata.yaml)."""
    return sorted(p for p in run_dir.iterdir() if p.is_dir() and (p / "metadata.yaml").exists())


def contact_points(bags):
    """(X, z) of gp_explorer's terrain GP (one point per GP_CELL cell) or None without pose data."""
    if not bags:
        return None
    try:
        X, z = gpx.load_bags(None, bags=bags)
    except SystemExit:
        return None
    return (X, z) if len(X) else None


def fit_hparams(run_dirs, n_iter: int = 200) -> dict:
    """Median of per-run GP fits (lengthscale, outputscale, noise)."""
    fits = []
    for d in run_dirs:
        pts = contact_points(run_bags(d))
        if pts is None or len(pts[0]) < 50:
            print(f"  {d.name}: too little data, skipped", flush=True)
            continue
        gp, lik = gpx.train_gp(*pts, CPU, n_iter)
        f = dict(run=d.name, n=len(pts[0]),
                 lengthscale=gp.covar_module.base_kernel.lengthscale.item(),
                 outputscale=gp.covar_module.outputscale.item(), noise=lik.noise.item())
        print(f"  {d.name}: {f['n']} cells, ls {f['lengthscale']:.3f} m, outputscale "
              f"{f['outputscale']:.4g}, noise {f['noise']:.3g}", flush=True)
        fits.append(f)
    if not fits:
        sys.exit("no run with enough data")
    return dict({k: float(np.median([f[k] for f in fits])) for k in ("lengthscale", "outputscale", "noise")},
                runs=fits)


def map_heights(pts, hp: dict, shape, x0: float, y0: float, res: float) -> torch.Tensor:
    """GP mean height on the model's grid; fixed kernel hyperparameters, constant mean = mean of z."""
    import gpytorch
    X, z = pts
    tx = torch.tensor(X, dtype=torch.float32)
    tz = torch.tensor(z, dtype=torch.float32)
    lik = gpytorch.likelihoods.GaussianLikelihood()
    gp = gpx.TerrainGP(tx, tz, lik)
    gp.covar_module.base_kernel.lengthscale = hp["lengthscale"]
    gp.covar_module.outputscale = hp["outputscale"]
    lik.noise = max(hp["noise"], 1e-6)
    with torch.no_grad():
        gp.mean_module.constant.fill_(float(tz.mean()))
    gp.eval()
    lik.eval()
    ny, nx = shape
    gx, gy = np.meshgrid(x0 + np.arange(nx) * res, y0 + np.arange(ny) * res)
    q = torch.tensor(np.column_stack([gx.ravel(), gy.ravel()]), dtype=torch.float32)
    out = []
    with torch.no_grad(), gpytorch.settings.fast_pred_var(), gpytorch.settings.max_cholesky_size(1_000_000):
        for chunk in q.split(10000):
            out.append(gp(chunk).mean)
    return torch.cat(out).reshape(ny, nx).contiguous()


def write_model(model_in: Path, grid, out: Path):
    """A copy of the TorchScript model with its ground map replaced (grid=None: flat)."""
    m = torch.jit.load(str(model_in), map_location="cpu")
    if not (hasattr(m, "terrain") and bool(m.terrain)):
        sys.exit(f"{model_in} is not a terrain model")
    if grid is None:
        grid = torch.zeros_like(m.grid)
    if tuple(grid.shape) != tuple(m.grid.shape):
        sys.exit(f"map shape {tuple(grid.shape)} != the model's {tuple(m.grid.shape)}")
    with torch.no_grad():
        m.grid.copy_(grid)
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".tmp")
    m.save(str(tmp))
    chk = torch.jit.load(str(tmp), map_location="cpu")
    if not torch.equal(chk.grid, grid):
        sys.exit("written map does not read back -- not deploying it")
    tmp.replace(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    h = sub.add_parser("hparams", help="fit the fixed GP hyperparameters (median of per-run fits)")
    h.add_argument("--runs", nargs="+", type=Path, required=True)
    h.add_argument("--out", type=Path, required=True)
    f = sub.add_parser("flat", help="the model with a flat map (a run's start)")
    f.add_argument("--model", type=Path, required=True)
    f.add_argument("--out", type=Path, required=True)
    r = sub.add_parser("refresh", help="the model with the map of a run's finished bags")
    r.add_argument("--model", type=Path, required=True)
    r.add_argument("--hparams", type=Path, required=True)
    r.add_argument("--bag-dir", type=Path, required=True)
    r.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()

    t0 = time.time()
    if a.cmd == "hparams":
        hp = fit_hparams([d.expanduser() for d in a.runs])
        json.dump(hp, open(a.out, "w"), indent=1)
        print(f"median of {len(hp['runs'])} runs: lengthscale {hp['lengthscale']:.3f} m, outputscale "
              f"{hp['outputscale']:.4g}, noise {hp['noise']:.3g} -> {a.out}")
    elif a.cmd == "flat":
        write_model(a.model, None, a.out)
        print(f"flat map -> {a.out}")
    else:
        hp = json.load(open(a.hparams))
        bags = run_bags(a.bag_dir)
        pts = contact_points(bags)
        m = torch.jit.load(str(a.model), map_location="cpu")
        if pts is None:
            write_model(a.model, None, a.out)
            print(f"no pose data in {a.bag_dir} yet -- flat map -> {a.out}")
        else:
            grid = map_heights(pts, hp, tuple(m.grid.shape), float(m.grid_x0), float(m.grid_y0),
                               float(m.grid_res))
            write_model(a.model, grid, a.out)
            print(f"map from {len(bags)} bags ({len(pts[0])} cells), heights {float(grid.min()):.3f}.."
                  f"{float(grid.max()):.3f} m -> {a.out}")
    print(f"done in {time.time() - t0:.1f} s", flush=True)


if __name__ == "__main__":
    main()
