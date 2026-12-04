"""Shared paths for the dynamics-exploration replay scripts."""
import os
from pathlib import Path

AL = Path(os.environ.get("AL_SCRIPTS", Path.home() / "AL_scripts"))          # bag folders
CACHE = Path(os.environ.get("DYN_REPLAY_CACHE", AL / "dyn_replay_cache"))    # extracted segments
HERE = Path(__file__).resolve().parent
V1_CALIB = HERE / "v1_calib.json"


def folder_path(name):
    p = Path(name)
    return p if p.is_absolute() or p.exists() else AL / name
